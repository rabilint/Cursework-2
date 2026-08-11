import serial
import time

PORT = '/dev/ttyACM0'  # Заміни на порт STM32, якщо він інший
BAUD = 115200

print(f"Підключення до {PORT}...")
try:
    ser = serial.Serial(PORT, BAUD, timeout=1)
    print("Успішно! Читаю сирі дані від STM32...\n")
    while True:
        if ser.in_waiting:
            raw_line = ser.readline()
            try:
                decoded = raw_line.decode('utf-8').strip()
                parts = decoded.split(',')
                if len(parts) == 3:
                    sp, y, u = parts
                    print(f"[{time.strftime('%H:%M:%S')}] STM32 Відправляє ШІМ: {u:>6} | STM32 Бачить швидкість: {y:>5} | Ціль: {sp}")
                else:
                    print(f"[СМІТТЯ/НЕПОВНИЙ ПАКЕТ] {decoded}")
            except UnicodeDecodeError:
                print(f"[ПОМИЛКА ДЕКОДУВАННЯ БАЙТІВ] {raw_line}")
        time.sleep(0.01)
except Exception as e:
    print(f"Помилка: {e}")
