import serial
import glob
import os
import time
import matplotlib.pyplot as plt
import matplotlib.animation as animation

BAUD_RATE = 115200
PORT_PATTERN = '/dev/ttyACM0'

RESULTS_DIR = 'scenarios_results'
if not os.path.exists(RESULTS_DIR):
    os.makedirs(RESULTS_DIR)

t_data, sp_data, y_data, u_data = [], [], [], []
counter = 0
ser = None
scenario_count = 1

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6))
fig.canvas.manager.set_window_title('PID Telemetry - Автоматичні Сценарії HIL')

line_sp, = ax1.plot([], [], label='Setpoint (SP)', color='blue', linestyle='--')
line_y, = ax1.plot([], [], label='Current (Y)', color='red')
line_u, = ax2.plot([], [], label='Control (U)', color='green')

ax1.set_ylabel('Speed (m/s)')
ax1.legend(loc='upper right')
ax1.grid(True)

ax2.set_ylabel('PWM Output')
ax2.legend(loc='upper right')
ax2.grid(True)

def scan_and_connect():
    ports = glob.glob(PORT_PATTERN)
    if not ports:
        return None
    try:
        s = serial.Serial(ports[0], BAUD_RATE, timeout=0.05)
        print(f"[{ports[0]}] Підключено. Готово до збору сценаріїв...")
        return s
    except serial.SerialException:
        return None

def update(frame):
    global ser, counter, scenario_count

    if ser is None or not ser.is_open:
        ser = scan_and_connect()
        if ser is not None:
            t_data.clear()
            sp_data.clear()
            y_data.clear()
            u_data.clear()
            counter = 0
            ax1.set_xlim(0, 1)
            ax2.set_xlim(0, 1)
        else:
            return line_sp, line_y, line_u

    try:
        while ser.in_waiting > 0:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                continue
            parts = line.split(',')
            if len(parts) == 3:
                try:
                    sp, y, u = map(float, parts)

                    # ПЕРЕХОПЛЕННЯ СИГНАЛУ СКИДАННЯ (-1.0)
                    if y == -1.0:
                        print(f"\n[АВТОМАТ] Отримано сигнал скидання! Зберігаємо сценарій {scenario_count}...")

                        if len(t_data) > 5:
                            filename = os.path.join(RESULTS_DIR, f"scenario_{scenario_count}_result.png")
                            fig.savefig(filename, dpi=300, bbox_inches='tight')
                            print(f"[УСПІХ] Сценарій {scenario_count} збережено у файл: {filename}")
                            scenario_count += 1

                        # Повністю очищуємо списки даних та лічильник
                        t_data.clear()
                        sp_data.clear()
                        y_data.clear()
                        u_data.clear()
                        counter = 0

                        # Очищаємо лінії графіків Matplotlib
                        line_sp.set_data([], [])
                        line_y.set_data([], [])
                        line_u.set_data([], [])

                        ax1.set_xlim(0, 1)
                        ax2.set_xlim(0, 1)
                        continue

                    t_data.append(counter)
                    sp_data.append(sp)
                    y_data.append(y)
                    u_data.append(u)
                    counter += 1
                except ValueError:
                    pass
    except (OSError, serial.SerialException):
        print("Зв'язок втрачено. Очікування мікроконтролера...")
        if ser:
            ser.close()
        ser = None
        return line_sp, line_y, line_u

    if len(t_data) > 0:
        line_sp.set_data(t_data, sp_data)
        line_y.set_data(t_data, y_data)
        line_u.set_data(t_data, u_data)

        x_min = t_data[0]
        x_max = t_data[-1] if t_data[-1] > t_data[0] else t_data[0] + 1

        ax1.set_xlim(x_min, x_max)
        try:
            ax1.set_ylim(0, 2.5)
        except ValueError:
            pass

        ax2.set_xlim(x_min, x_max)
        try:
            ax2.set_ylim(0, 1050)
        except ValueError:
            pass

    return line_sp, line_y, line_u

print("Запуск повністю автоматизованого тестового стенду...")
ani = animation.FuncAnimation(fig, update, interval=20, cache_frame_data=False)
plt.tight_layout()
plt.show()

if ser:
    ser.close()