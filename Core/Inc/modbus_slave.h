//
// Created by rabilint on 23.07.26.
//

#ifndef PI_MODBUS_SLAVE_H
#define PI_MODBUS_SLAVE_H

#include "main.h"
#include "cmsis_os.h"

#define SLAVE_ID 1
#define HOLDING_REG_COUNT 12

extern uint16_t usRegHoldingBuf[HOLDING_REG_COUNT];
void StartModbusTask(void *argument);
void Modbus_RxByte(uint8_t byte);

#endif //PI_MODBUS_SLAVE_H
