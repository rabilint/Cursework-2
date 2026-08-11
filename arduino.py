import time
import struct
from pymodbus.client import ModbusSerialClient

# --- НАЛАШТУВАННЯ ---
PORT = '/dev/ttyACM0'  # Порт Arduino
BAUDRATE = 115200       # Швидкість (перевір значення в Serial.begin)
SLAVE_ID = 2           # Modbus Unit ID

def float_to_registers(val: float) -> list[int]:
    """Конвертує float32 у два 16-бітних регістри Modbus (Big-Endian)."""
    b = struct.pack('>f', val)
    return list(struct.unpack('>HH', b))

def registers_to_float(regs: list[int]) -> float:
    """Конвертує два 16-бітних регістри Modbus у float32."""
    b = struct.pack('>HH', regs[0], regs[1])
    return struct.unpack('>f', b)[0]

client = ModbusSerialClient(
    port=PORT,
    baudrate=BAUDRATE,
    parity='N',
    stopbits=1,
    bytesize=8,
    timeout=1.0
)

if not client.connect():
    print(f"[-] Не вдалося відкрити порт {PORT}")
    exit(1)

print(f"[+] Успішно підключено до {PORT}\n")

try:
    # 1. Читання Conveyor_Weight (Регістри 0, 1)
    res = client.read_holding_registers(address=0, count=2, device_id=SLAVE_ID)
    if res.isError():
        print(f"[-] Помилка читання Conveyor_Weight (Reg 0-1): {res}")
    else:
        val = registers_to_float(res.registers)
        print(f"[+] Conveyor_Weight (Reg 0-1): {val:.2f}")

    # 2. Читання Friction_Coeff (Регістри 2, 3)
    res = client.read_holding_registers(address=2, count=2, device_id=SLAVE_ID)
    if res.isError():
        print(f"[-] Помилка читання Friction_Coeff (Reg 2-3): {res}")
    else:
        val = registers_to_float(res.registers)
        print(f"[+] Friction_Coeff (Reg 2-3): {val:.4f}")

    # 3. Читання Conveyor_Angle (Регістри 4, 5)
    res = client.read_holding_registers(address=4, count=2, device_id=SLAVE_ID)
    if res.isError():
        print(f"[-] Помилка читання Conveyor_Angle (Reg 4-5): {res}")
    else:
        val = registers_to_float(res.registers)
        print(f"[+] Conveyor_Angle (Reg 4-5): {val:.2f}")

    # 4. Запис у Conveyor_Angle (Регістри 4, 5)
    test_angle = 12.5
    regs_to_write = float_to_registers(test_angle)

    print(f"\n[...] Спроба запису {test_angle} у Conveyor_Angle (Reg 4-5)...")
    write_res = client.write_registers(address=4, values=regs_to_write, device_id=SLAVE_ID)

    if write_res.isError():
        print(f"[-] Помилка запису: {write_res}")
    else:
        print("[+] Запис успішний. Перевірка...")
        time.sleep(0.1)
        res = client.read_holding_registers(address=4, count=2, device_id=SLAVE_ID)
        if not res.isError():
            read_val = registers_to_float(res.registers)
            print(f"[+] Зчитано після запису: {read_val:.2f}")

finally:
    client.close()
    print("\n[+] З'єднання закрито.")
