/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "usbd_cdc_if.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include "modbus_slave.h"
#include "tim.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
/* USER CODE BEGIN PTD */
typedef struct
{
  float setpoint;
  float current_y;
  float current_u;
} TelemetryMsg_t;

typedef struct
{
  float Ki;
  float Kp;
  float Ts;

  float out_max;
  float out_min;
  float integral_sum;
}PI_Controller;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
char safe_buffer[16];
volatile uint8_t new_uart_data_ready = 0;
#define RX_BUFF_SIZE 32
uint8_t rx_dma_buffer[RX_BUFF_SIZE];
char str_buf[16];
int str_indx = 0;
volatile float current_speed = 0.0f;

///Важливі фіз. змінні
PI_Controller conveyor_pi = {
  .Kp = 90.0f,
  .Ki = 15.0f,
  .Ts = 0.01f,
  .out_max = 1000.0f,
  .out_min = 0.0f,
  .integral_sum = 0.0f
};

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern UART_HandleTypeDef huart1;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for PI */
osThreadId_t PIHandle;
uint32_t PIBuffer[ 256 ];
osStaticThreadDef_t PIControlBlock;
const osThreadAttr_t PI_attributes = {
  .name = "PI",
  .cb_mem = &PIControlBlock,
  .cb_size = sizeof(PIControlBlock),
  .stack_mem = &PIBuffer[0],
  .stack_size = sizeof(PIBuffer),
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for ModbusTask */
osThreadId_t ModbusTaskHandle;
uint32_t ModbusTaskBuffer[ 512 ];
osStaticThreadDef_t ModbusTaskControlBlock;
const osThreadAttr_t ModbusTask_attributes = {
  .name = "ModbusTask",
  .cb_mem = &ModbusTaskControlBlock,
  .cb_size = sizeof(ModbusTaskControlBlock),
  .stack_mem = &ModbusTaskBuffer[0],
  .stack_size = sizeof(ModbusTaskBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
float PI_Update(PI_Controller *pi, float setpoint, float measure)
{
  float error = setpoint - measure;

  float P_out = pi->Kp * error;
  float temp_integral = pi->integral_sum + (pi->Ki * pi->Ts * error);

  if (temp_integral > pi->out_max)
  {
    temp_integral = pi->out_max;
  }else if (temp_integral < pi->out_min)
  {
    temp_integral = pi->out_min;
  }
  pi->integral_sum = temp_integral;

  float output = P_out + temp_integral;
  if (output > pi->out_max) {
    output = pi->out_max;
  } else if (output < pi->out_min)
  {
    output = pi->out_min;
  }

  return output;
}
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartTask02(void *argument);
void StartModbusTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of PI */
  PIHandle = osThreadNew(StartTask02, NULL, &PI_attributes);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

  /* creation of ModbusTask */
  ModbusTaskHandle = osThreadNew(StartModbusTask, NULL, &ModbusTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the PI thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_dma_buffer, RX_BUFF_SIZE);
  /* Infinite loop */
  uint32_t tick_count = osKernelGetTickCount();
  const uint32_t task_period = 10U;


  float control_output = 0.0f;
  static uint16_t prev_reset_state = 0;
  uint32_t init_kp;
  memcpy(&init_kp, &conveyor_pi.Kp, sizeof(float));
  usRegHoldingBuf[7] = (init_kp >> 16) & 0xFFFF;
  usRegHoldingBuf[8] = init_kp & 0xFFFF;

  uint32_t init_ki;
  memcpy(&init_ki, &conveyor_pi.Ki, sizeof(float));
  usRegHoldingBuf[9] = (init_ki >> 16) & 0xFFFF;
  usRegHoldingBuf[10] = init_ki & 0xFFFF;


  for(;;)
  {

    if (new_uart_data_ready)
    {

      float parsed = strtof(safe_buffer, NULL);
      if (parsed >= 0.0f && parsed < 1000.0f) {
        current_speed = parsed;
      }
      new_uart_data_ready = 0;
    }

    taskENTER_CRITICAL();
    uint32_t target_int = (usRegHoldingBuf[4] << 16) | usRegHoldingBuf[5];
    uint32_t modbus_Kp = (usRegHoldingBuf[7] << 16) | usRegHoldingBuf[8];
    uint32_t modbus_Ki = (usRegHoldingBuf[9] << 16) | usRegHoldingBuf[10];
    taskEXIT_CRITICAL();
    float target_speed,Ki,Kp;
    memcpy(&target_speed, &target_int, sizeof(float));
    memcpy(&Kp,&modbus_Kp,sizeof(float));
    memcpy(&Ki,&modbus_Ki,sizeof(float));
    conveyor_pi.Kp = Kp;
    conveyor_pi.Ki = Ki;

    uint16_t current_reset_state = usRegHoldingBuf[6];
    if (current_reset_state != 0)
    {
      if (prev_reset_state == 0)
      {
        conveyor_pi.integral_sum = 0.0f;
      }
      control_output = 0.0f;
    }
    else
    {
      control_output = PI_Update(&conveyor_pi, target_speed, current_speed);
    }
    prev_reset_state = current_reset_state;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, control_output);

    uint32_t rx_start = osKernelGetTickCount();

    __HAL_UART_CLEAR_OREFLAG(&huart1);

    taskENTER_CRITICAL();
    uint32_t y_int;
    memcpy(&y_int, &current_speed,sizeof(uint32_t));
    usRegHoldingBuf[0] = (y_int >> 16) & 0xFFFF;
    usRegHoldingBuf[1] = y_int & 0xFFFF;

    uint32_t u_int;
    memcpy(&u_int, &control_output, sizeof(uint32_t));
    usRegHoldingBuf[2] = (u_int >> 16) & 0xFFFF;
    usRegHoldingBuf[3] = u_int & 0xFFFF;

    taskEXIT_CRITICAL();

    tick_count += task_period;
    osDelayUntil(tick_count);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartModbusTask */
/**
* @brief Function implementing the ModbusTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartModbusTask */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == USART1)
  {
    // Параметр Size показує, скільки саме байтів реально прийшло від Arduino
    for (uint16_t i = 0; i < Size; i++)
    {
      char rx_char = (char)rx_dma_buffer[i];

      // Якщо зустріли кінець рядка
      if (rx_char == '\n' || rx_char == '\r')
      {
        if (str_indx > 0)
        {
          str_buf[str_indx] = '\0'; // Закриваємо рядок
          if (new_uart_data_ready == 0) {
            strcpy(safe_buffer,str_buf);
            new_uart_data_ready = 1;
          }
          str_indx = 0;
        }
        break; // Виходимо з циклу обробки цього пакету
      }
      // Фільтруємо лише цифри та крапку
      else if ((rx_char >= '0' && rx_char <= '9') || rx_char == '.')
      {
        if (str_indx < (sizeof(str_buf) - 1))
        {
          str_buf[str_indx++] = rx_char;
        }
        else
        {
          str_indx = 0; // Захист від переповнення внутрішнього буфера
        }
      }
    }

    // ОБОВ'ЯЗКОВО перезапускаємо DMA для прийому наступного рядка від Arduino
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_dma_buffer, RX_BUFF_SIZE);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART1) {
    __HAL_UART_CLEAR_OREFLAG(huart);
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_dma_buffer, RX_BUFF_SIZE);
  }
}
/* USER CODE END Application */

