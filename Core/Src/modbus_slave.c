//
// Created by rabilint on 23.07.26.
//
#include "modbus_slave.h"
#include <string.h>
#include "usbd_cdc_if.h"
#include "usart.h"

uint16_t usRegHoldingBuf[HOLDING_REG_COUNT] = {0};
static uint8_t rx_buffer[128];
static uint8_t rx_index = 0;
static uint32_t last_rx_time = 0;

static uint16_t Modbus_CRC16(uint8_t *buffer, uint16_t length) {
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

void Modbus_RxByte(uint8_t byte)
{
    if (rx_index < sizeof(rx_buffer))
    {
        rx_buffer[rx_index++] = byte;
        last_rx_time = HAL_GetTick();
    }
}

static void Process_Modbus_Packet(void) {
    if (rx_index < 4) return;

    if (rx_buffer[0] != SLAVE_ID)
    {
        taskENTER_CRITICAL();
        rx_index = 0;
        taskEXIT_CRITICAL();
        return;
    }

    uint16_t incoming_crc = rx_buffer[rx_index - 2] | (rx_buffer[rx_index - 1] << 8);
    if (Modbus_CRC16(rx_buffer, rx_index - 2) != incoming_crc)
    {
        taskENTER_CRITICAL();
        rx_index = 0;
        taskEXIT_CRITICAL();
        return;
    }

    uint8_t func_code = rx_buffer[1];
    uint8_t tx_buffer[128];
    uint16_t tx_len = 0;

    if (func_code == 0x03)
    {
        uint16_t start_address = (rx_buffer[2] << 8) | rx_buffer[3];
        uint16_t reg_count = (rx_buffer[4] << 8) | rx_buffer[5];

        if ((start_address + reg_count) <= HOLDING_REG_COUNT)
        {
            tx_buffer[0] = SLAVE_ID;
            tx_buffer[1] = func_code;
            tx_buffer[2] = reg_count * 2;
            tx_len = 3;

            taskENTER_CRITICAL();
            for (int i = 0; i < reg_count; i++)
            {
                uint16_t reg_val = usRegHoldingBuf[start_address + i];
                tx_buffer[tx_len++] = (reg_val >> 8) & 0xFF;
                tx_buffer[tx_len++] = reg_val & 0xFF;
            }

            uint16_t crc = Modbus_CRC16(tx_buffer, tx_len);

            tx_buffer[tx_len++] = crc & 0xFF;
            tx_buffer[tx_len++] = (crc >> 8) & 0xFF;
            taskEXIT_CRITICAL();

            CDC_Transmit_FS(tx_buffer, tx_len);
        }
    }
    else if (func_code == 0x06)
    {
        uint16_t reg_address = (rx_buffer[2] << 8) | rx_buffer[3];
        uint16_t reg_val = (rx_buffer[4] << 8) | rx_buffer[5];

        if (reg_address < HOLDING_REG_COUNT)
        {
            taskENTER_CRITICAL();
            usRegHoldingBuf[reg_address] = reg_val;

            memcpy(tx_buffer, rx_buffer, 6);

            uint16_t crc = Modbus_CRC16(tx_buffer, 6);
            tx_buffer[6] = crc & 0xFF;
            tx_buffer[7] = (crc >> 8) & 0xFF;

            taskEXIT_CRITICAL();
            CDC_Transmit_FS(tx_buffer, 8);
        }
    }
    else if (func_code == 0x10)
    {
        uint16_t start_address = (rx_buffer[2] << 8) | rx_buffer[3];
        uint16_t reg_count = (rx_buffer[4] << 8) | rx_buffer[5];
        uint8_t byte_count = rx_buffer[6];

        if ((start_address + reg_count) <= HOLDING_REG_COUNT && byte_count == reg_count * 2)
        {
            taskENTER_CRITICAL();
            for (int i = 0; i < reg_count; i++)
            {
                usRegHoldingBuf[start_address + i] = (rx_buffer[7 + i*2] << 8) | rx_buffer[8 + i*2];
            }

            memcpy(tx_buffer, rx_buffer, 6);
            uint16_t crc = Modbus_CRC16(tx_buffer, 6);
            tx_buffer[6] = crc & 0xFF;
            tx_buffer[7] = (crc >> 8) & 0xFF;

            taskEXIT_CRITICAL();
            CDC_Transmit_FS(tx_buffer, 8);
        }
    }

    taskENTER_CRITICAL();
    rx_index = 0;
    taskEXIT_CRITICAL();
}

void StartModbusTask(void *argument)
{
    for (;;)
    {
        if (rx_index > 0 && HAL_GetTick() - last_rx_time > 100)
        {
            Process_Modbus_Packet();
        }
        osDelay(5);
    }
}