#include <Arduino.h>
#include "Arduino_LED_Matrix.h"

// --- НАЛАШТУВАННЯ MODBUS ---
#define SLAVE_ID 2
#define HOLDING_REG_COUNT 10
uint16_t mb_regs[HOLDING_REG_COUNT] = {0};

uint8_t mb_buf[64];
uint8_t mb_idx = 0;
uint32_t last_mb_rx_time = 0;

// --- ФІЗИЧНІ ЗМІННІ ---
static float current = 0.0f;

constexpr float L = 0.0066f;
constexpr float R = 0.65f;
constexpr float Ke = 3.47f;
constexpr float Kt = 3.47f;
constexpr float J = 0.26f;
constexpr float b = 0.098f; 
constexpr float dt = 0.001f;
constexpr float r = 0.2f;
constexpr int G = 10;
constexpr float eta = 0.90f;

const int pwmPin = 2;
volatile uint32_t t_rise = 0;
volatile uint32_t period_raw = 0;
volatile uint32_t high_raw = 0;
volatile bool data_ready = false;
volatile bool newPulse = false;

float speed_omega = 0.0f;
float linear_speed = 0.0f;

float conveyor_angle_deg = 0.0f;
float conveyor_weight = 150.0f;
float friction_coeff = 0.03f;
bool send_reset_flag = false;

volatile uint32_t last_time_ISR = micros();

ArduinoLEDMatrix matrix;

// Утиліта для запису float у Modbus регістри на старті
void float_to_regs(float val, uint16_t *regs) {
    uint32_t *ptr = (uint32_t*)&val;
    regs[0] = (*ptr >> 16) & 0xFFFF;
    regs[1] = *ptr & 0xFFFF;
}


void HardwareTimer_Capture_ISR() {
    // 1. Читаємо значення безпосередньо з апаратного регістра захоплення таймера.
    // Це значення зафіксовано апаратно в наносекундах перепаду, без програмної затримки.
    uint32_t captured_value = micros();
    last_time_ISR = captured_value;
    // 2. Аналізуємо апаратний статус: який фронт викликав переривання?
    if (digitalRead(pwmPin)) {
        // Зафіксовано перехід 0 -> 1
        period_raw = captured_value - t_rise; // Розрахунок повного періоду
        t_rise = captured_value;              // Збереження мітки для наступного циклу

        data_ready = true; // Маємо повні дані для одного циклу ШІМ
    }
    else {
        // Зафіксовано перехід 1 -> 0
        high_raw = captured_value - t_rise;   // Розрахунок тривалості імпульсу


    }

}

void setup() {
    Serial.begin(115200);  // Порт до ПК (SCADA Modbus)
    Serial.setTimeout(0);

    Serial1.begin(115200); // Порт до STM32 (HIL Ping-Pong)
    Serial1.setTimeout(0);

    pinMode(LED_BUILTIN, OUTPUT);

    // Ініціалізація регістрів стартовими значеннями
    float_to_regs(150.0f, &mb_regs[0]); // Маса
    float_to_regs(0.03f, &mb_regs[2]);  // Тертя
    float_to_regs(0.0f,  &mb_regs[4]);  // Кут

    pinMode(pwmPin, INPUT_PULLUP);

    attachInterrupt(pwmPin,HardwareTimer_Capture_ISR, CHANGE);

    matrix.loadSequence(LEDMATRIX_ANIMATION_HEARTBEAT);
    matrix.begin();
    matrix.play(true);
}

// --- РОЗРАХУНОК CRC16 ---
uint16_t Modbus_CRC16(uint8_t *buffer, uint8_t length) {
    uint16_t crc = 0xFFFF;
    for (int pos = 0; pos < length; pos++) {
        crc ^= (uint16_t)buffer[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

// --- ОБРОБКА MODBUS ПАКЕТІВ ВІД SCADA ---
void process_modbus() {
    if (mb_idx < 4) return;
    if (mb_buf[0] != SLAVE_ID) { mb_idx = 0; return; }

    uint16_t incoming_crc = mb_buf[mb_idx - 2] | (mb_buf[mb_idx - 1] << 8);
    if (Modbus_CRC16(mb_buf, mb_idx - 2) != incoming_crc) { mb_idx = 0; return; }

    uint8_t func_code = mb_buf[1];
    uint8_t tx_buffer[64];
    uint16_t tx_len = 0;

    if (func_code == 0x03) {
        uint16_t start_addr = (mb_buf[2] << 8) | mb_buf[3];
        uint16_t reg_count  = (mb_buf[4] << 8) | mb_buf[5];
        if ((start_addr + reg_count) <= HOLDING_REG_COUNT) {
            tx_buffer[0] = SLAVE_ID;
            tx_buffer[1] = func_code;
            tx_buffer[2] = reg_count * 2;
            tx_len = 3;
            for (int i = 0; i < reg_count; i++) {
                uint16_t val = mb_regs[start_addr + i];
                tx_buffer[tx_len++] = (val >> 8) & 0xFF;
                tx_buffer[tx_len++] = val & 0xFF;
            }
            uint16_t crc = Modbus_CRC16(tx_buffer, tx_len);
            tx_buffer[tx_len++] = crc & 0xFF;
            tx_buffer[tx_len++] = (crc >> 8) & 0xFF;
            Serial.write(tx_buffer, tx_len);
        }
    }
    else if (func_code == 0x06) {
        uint16_t reg_addr = (mb_buf[2] << 8) | mb_buf[3];
        uint16_t reg_val  = (mb_buf[4] << 8) | mb_buf[5];
        if (reg_addr < HOLDING_REG_COUNT) {
            mb_regs[reg_addr] = reg_val;
            memcpy(tx_buffer, mb_buf, 6);
            uint16_t crc = Modbus_CRC16(tx_buffer, 6);
            tx_buffer[6] = crc & 0xFF;
            tx_buffer[7] = (crc >> 8) & 0xFF;
            Serial.write(tx_buffer, 8);
        }
    }
    else if (func_code == 0x10) {
        uint16_t start_addr = (mb_buf[2] << 8) | mb_buf[3];
        uint16_t reg_count  = (mb_buf[4] << 8) | mb_buf[5];
        uint8_t byte_count  = mb_buf[6];
        if ((start_addr + reg_count) <= HOLDING_REG_COUNT && byte_count == reg_count * 2) {
            for (int i = 0; i < reg_count; i++) {
                mb_regs[start_addr + i] = (mb_buf[7 + i*2] << 8) | mb_buf[8 + i*2];
            }
            memcpy(tx_buffer, mb_buf, 6);
            uint16_t crc = Modbus_CRC16(tx_buffer, 6);
            tx_buffer[6] = crc & 0xFF;
            tx_buffer[7] = (crc >> 8) & 0xFF;
            Serial.write(tx_buffer, 8);
        }
    }
    mb_idx = 0;
}

// Збір байтів з USB від ПК
void poll_modbus() {
    while (Serial.available() > 0) {
        if (mb_idx < sizeof(mb_buf)) {
            mb_buf[mb_idx++] = Serial.read();
            last_mb_rx_time = millis();
        } else {
            Serial.read(); // Дропаємо сміття при переповненні
        }
    }
    if (mb_idx > 0 && (millis() - last_mb_rx_time) > 10) {
        process_modbus();
    }
}

// --- ФІЗИКА ДВИГУНА ---
void sim_motor_step(float pwm_duty_cycle, float conveyor_weight_kg, float &current)
{
    float V_applied = (pwm_duty_cycle / 1000.0f) * 420.0f;
    float Ea = Ke * speed_omega;
    float derivative_i = (V_applied - current * R - Ea) / L;
    float i_new = current + derivative_i * dt;

    float Tm = Kt * i_new;
    float alpha_rad = conveyor_angle_deg * PI / 180.0f;
    float Ff = conveyor_weight_kg * 9.81f * friction_coeff * cos(alpha_rad);
    float Fg = conveyor_weight_kg * 9.81f * sin(alpha_rad);
    float Tl = ((Ff + Fg) * r) / ( G * eta );

    float J_total = J + conveyor_weight_kg * pow(r / G, 2);
    float derivative_w = (Tm - b * speed_omega - Tl) / J_total;

    speed_omega += derivative_w * dt;
    if (speed_omega < 0) speed_omega = 0;

    linear_speed = (speed_omega * r) / G;
    current = i_new;
}



static uint32_t last_time = micros();
float pwm_duty_cycle = 0;
String inString = "";

void loop()
{

    if (data_ready)
    {
        noInterrupts();
        unsigned long copyHigh = high_raw;
        unsigned long copyPeriod = period_raw;
        data_ready = false;
        interrupts();

        if (copyPeriod > 0)
        {
            pwm_duty_cycle = ((float)copyHigh / (float)copyPeriod) * 1000.0f;
        }


    }
    // 1. Слухаємо команди від SCADA Ignition
    poll_modbus();

    // 2. Читаємо актуальні значення з регістрів (SCADA їх оновлює)
    uint32_t w_int = ((uint32_t)mb_regs[0] << 16) | mb_regs[1];
    conveyor_weight = *(float*)&w_int;

    uint32_t f_int = ((uint32_t)mb_regs[2] << 16) | mb_regs[3];
    friction_coeff = *(float*)&f_int;

    uint32_t a_int = ((uint32_t)mb_regs[4] << 16) | mb_regs[5];
    conveyor_angle_deg = *(float*)&a_int;

    if (mb_regs[6] == 1) {
        conveyor_weight = 150.0f;
        friction_coeff = 0.03f;
        conveyor_angle_deg = 0.0f;
        current = 0.0f;
        speed_omega = 0.0f;
        linear_speed = 0.0f;
        send_reset_flag = true;

        // Скидаємо регістри назад
        float_to_regs(conveyor_weight, &mb_regs[0]);
        float_to_regs(friction_coeff,  &mb_regs[2]);
        float_to_regs(conveyor_angle_deg, &mb_regs[4]);
        mb_regs[6] = 0;
    }

    // Індикація перевантаження
    digitalWrite(LED_BUILTIN, conveyor_weight > 500 ? HIGH : LOW);

    uint32_t current_time = micros();

    // 3. Жорсткий час: 1 мс
    if (current_time - last_time >= 1000 )
    {
        sim_motor_step(pwm_duty_cycle, conveyor_weight, current);
        last_time += 1000;
        Serial1.print(linear_speed, 3);
        Serial1.print('\n');

        if (current_time - last_time_ISR >= 20000)
        {
            if (digitalRead(pwmPin) == HIGH) pwm_duty_cycle = 1000;
            if (digitalRead(pwmPin) == LOW) pwm_duty_cycle = 0;
        }
    }

    // 4. Ping-Pong зі STM32

}