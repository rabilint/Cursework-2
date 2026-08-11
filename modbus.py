import time
import struct
from pymodbus.client import ModbusSerialClient

# Налаштування порту (/dev/ttyACM0 для Linux)
PORT = '/dev/ttyACM1'
BAUDRATE = 115200
SLAVE_ID = 1

def float_from_registers(regs):
    """Конвертація двох 16-бітних регістрів у float32 (Big-Endian)"""
    packed = struct.pack('>HH', regs[0], regs[1])
    return struct.unpack('>f', packed)[0]

def float_to_registers(value):
    """Конвертація float32 у два 16-бітні регістри (Big-Endian)"""
    packed = struct.pack('>f', value)
    return list(struct.unpack('>HH', packed))

def read_registers_safe(client, address, count, slave_id):
    """Універсальне читання регістрів для будь-якої версії pymodbus (2.x, 3.x, 4.x)"""
    kwargs_options = [
        {'slave': slave_id},
        {'unit': slave_id},
        {'device_id': slave_id},
        {}  # Якщо SLAVE_ID = 1 за замовчуванням
    ]

    for kw in kwargs_options:
        try:
            return client.read_holding_registers(address, count=count, **kw)
        except TypeError:
            try:
                return client.read_holding_registers(address=address, count=count, **kw)
            except TypeError:
                continue
    raise RuntimeError("Не вдалося підібрати сумісні аргументи для вашої версії pymodbus.")

def write_register_safe(client, address, value, slave_id):
    """Універсальний запис регістра для будь-якої версії pymodbus"""
    kwargs_options = [
        {'slave': slave_id},
        {'unit': slave_id},
        {'device_id': slave_id},
        {}
    ]

    for kw in kwargs_options:
        try:
            return client.write_register(address, value=value, **kw)
        except TypeError:
            try:
                return client.write_register(address=address, value=value, **kw)
            except TypeError:
                continue
    raise RuntimeError("Не вдалося підібрати сумісні аргументи для вашої версії pymodbus.")

def write_registers_safe(client, address, values, slave_id):
    """Універсальний запис КІЛЬКОХ регістрів (Функція 0x10)"""
    kwargs_options = [
        {'slave': slave_id},
        {'unit': slave_id},
        {'device_id': slave_id},
        {}
    ]

    for kw in kwargs_options:
        try:
            return client.write_registers(address, values=values, **kw)
        except TypeError:
            try:
                return client.write_registers(address=address, values=values, **kw)
            except TypeError:
                continue
    raise RuntimeError("Не вдалося підібрати сумісні аргументи для вашої версії pymodbus.")

def main():
    client = ModbusSerialClient(port=PORT, baudrate=BAUDRATE, timeout=1)

    if not client.connect():
        print(f"Помилка підключення до {PORT}. Перевірте права доступу та порт.")
        return

    print("Підключено до контролера. Початок опитування Modbus...")
    target_speeds_test = [2.5, 0.0] # Тестові значення SP
    test_idx = 0

    try:
        while True:
            # 1. Задаємо нову уставку (SP) кожні 15 секунд
            if int(time.time()) % 15 == 0:
                new_sp = target_speeds_test[test_idx % 2]
                print(f"\n>>> ВСТАНОВЛЕННЯ НОВОЇ УСТАВКИ: {new_sp} m/s")

                # Конвертуємо float у два 16-бітних регістри і записуємо (Multiple Registers)
                sp_regs = float_to_registers(new_sp)

                # Використовуємо нашу нову безпечну функцію
                write_registers_safe(client, 4, sp_regs, SLAVE_ID)

                test_idx += 1
                time.sleep(1) # Захист від спаму в межах тієї ж секунди

            # 2. Читання стану системи
            result = read_registers_safe(client, 0, 6, SLAVE_ID)

            if result and not result.isError():
                current_speed = float_from_registers(result.registers[0:2])
                pwm_output = float_from_registers(result.registers[2:4])
                target_speed = float_from_registers(result.registers[4:6])

                print(f"SP: {target_speed:.2f} m/s | Y: {current_speed:.2f} m/s | U (PWM): {pwm_output:.2f}")
            else:
                print("Помилка читання даних (Таймаут або пошкоджений CRC)")

            time.sleep(0.5)

    except KeyboardInterrupt:
        print("\nЗупинка тесту...")
    finally:
        client.close()

if __name__ == "__main__":
    main()
