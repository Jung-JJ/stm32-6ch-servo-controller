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
#include "can.h"
#include "tim.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SERVO_COUNT       6U
#define SERVO_CENTER_US 1500U
#define SERVO_STEP_US     10U
/* MG996R (180 deg type): 500..2500 us = 0..180 deg.
   Pulses are clamped to keep clear of the mechanical end stops. */
#define SERVO_MIN_US     600U
#define SERVO_MAX_US    2400U
#define SERVO6_INDEX       5U
#define COMMAND_CAN_ID 0x100U
#define ACK_CAN_ID     0x101U
#define STATUS_CAN_ID  0x102U
#define SERVO6_MIN_DEG    90U
#define SERVO_MAX_DEG    180U
#define LOOP_PERIOD_MS    20U
#define STATUS_TICKS      50U /* 50 * 20 ms = 1 s */
#define RX_LED_TICKS     100U /* 100 * 20 ms = 2 s */
#define IDLE_LED_TICKS    25U /* 25 * 20 ms = 0.5 s */
#define LED_PORT        GPIOB
#define LED_PIN         GPIO_PIN_1

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static uint16_t angle_to_pulse_us(uint32_t servo, uint8_t degrees)
{
  uint32_t pulse;

  if (servo == SERVO6_INDEX)
  {
    /* Servo 6 keeps the 1000..2000 us scale; its linkage has jammed before. */
    return (uint16_t)(1000U + ((uint32_t)degrees * 1000U) / 180U);
  }

  pulse = 500U + ((uint32_t)degrees * 2000U) / 180U;
  if (pulse < SERVO_MIN_US)
  {
    pulse = SERVO_MIN_US;
  }
  else if (pulse > SERVO_MAX_US)
  {
    pulse = SERVO_MAX_US;
  }
  return (uint16_t)pulse;
}

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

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
  /* USER CODE BEGIN StartDefaultTask */
  const uint32_t channels[SERVO_COUNT] = {
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3,
    TIM_CHANNEL_4, TIM_CHANNEL_1, TIM_CHANNEL_2
  };
  TIM_HandleTypeDef *timers[SERVO_COUNT] = {
    &htim2, &htim2, &htim2, &htim2, &htim3, &htim3
  };
  uint16_t current_us[SERVO_COUNT] = {
    SERVO_CENTER_US, SERVO_CENTER_US, SERVO_CENTER_US,
    SERVO_CENTER_US, SERVO_CENTER_US, SERVO_CENTER_US
  };
  uint16_t target_us[SERVO_COUNT] = {
    SERVO_CENTER_US, SERVO_CENTER_US, SERVO_CENTER_US,
    SERVO_CENTER_US, SERVO_CENTER_US, SERVO_CENTER_US
  };
  CAN_RxHeaderTypeDef rx_header;
  CAN_TxHeaderTypeDef tx_header = {0};
  uint8_t rx_data[8];
  uint32_t tx_mailbox;
  uint32_t led_ticks = 0;
  uint32_t rx_led_ticks = 0;
  uint32_t status_ticks = 0;
  CAN_TxHeaderTypeDef status_header = {0};
  uint8_t status_data[5];
  /* RCC_CSR[31:24]: why the MCU last reset. Read once, then clear. */
  const uint8_t reset_flags = (uint8_t)(RCC->CSR >> 24);
  __HAL_RCC_CLEAR_RESET_FLAGS();

  status_header.StdId = STATUS_CAN_ID;
  status_header.IDE = CAN_ID_STD;
  status_header.RTR = CAN_RTR_DATA;
  status_header.DLC = sizeof(status_data);
  status_header.TransmitGlobalTime = DISABLE;

  tx_header.StdId = ACK_CAN_ID;
  tx_header.IDE = CAN_ID_STD;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = SERVO_COUNT;
  tx_header.TransmitGlobalTime = DISABLE;

  /* Standard CAN ID 0x100, DLC 6: servo 1..6 as integer degrees.
     Servo 1..5: 0..180. Servo 6: 90..180 only. */
  for(;;)
  {
    while (HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0) > 0U)
    {
      if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
      {
        break;
      }
      if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA ||
          rx_header.StdId != COMMAND_CAN_ID || rx_header.DLC != SERVO_COUNT)
      {
        continue;
      }

      uint8_t valid = 1U;
      for (uint32_t i = 0; i < SERVO_COUNT; ++i)
      {
        if (rx_data[i] > SERVO_MAX_DEG ||
            (i == SERVO6_INDEX && rx_data[i] < SERVO6_MIN_DEG))
        {
          valid = 0U;
        }
      }
      if (valid != 0U)
      {
        rx_led_ticks = RX_LED_TICKS; /* Solid LED after a valid command. */
        led_ticks = 0U;
        for (uint32_t i = 0; i < SERVO_COUNT; ++i)
        {
          target_us[i] = angle_to_pulse_us(i, rx_data[i]);
        }
        /* Echo accepted angles on 0x101 so the PC can confirm MCU reception. */
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0U)
        {
          (void)HAL_CAN_AddTxMessage(&hcan, &tx_header, rx_data, &tx_mailbox);
        }
      }
    }

    for (uint32_t i = 0; i < SERVO_COUNT; ++i)
    {
      if (current_us[i] + SERVO_STEP_US < target_us[i])
      {
        current_us[i] += SERVO_STEP_US;
      }
      else if (current_us[i] > target_us[i] + SERVO_STEP_US)
      {
        current_us[i] -= SERVO_STEP_US;
      }
      else
      {
        current_us[i] = target_us[i];
      }
      __HAL_TIM_SET_COMPARE(timers[i], channels[i], current_us[i]);
    }

    /* Debug status while commands arrive: reset flags, uptime (s, LE), TEC, REC. */
    if (status_ticks > 0U)
    {
      --status_ticks;
    }
    else if (rx_led_ticks > 0U && HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0U)
    {
      const uint32_t uptime_s = HAL_GetTick() / 1000U;
      const uint32_t esr = hcan.Instance->ESR;
      status_data[0] = reset_flags;
      status_data[1] = (uint8_t)uptime_s;
      status_data[2] = (uint8_t)(uptime_s >> 8);
      status_data[3] = (uint8_t)(esr >> 16);
      status_data[4] = (uint8_t)(esr >> 24);
      if (HAL_CAN_AddTxMessage(&hcan, &status_header, status_data, &tx_mailbox) == HAL_OK)
      {
        status_ticks = STATUS_TICKS - 1U;
      }
    }

    if (rx_led_ticks > 0U)
    {
      HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
      --rx_led_ticks;
    }
    else if (++led_ticks >= IDLE_LED_TICKS)
    {
      led_ticks = 0U;
      HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
    }
    osDelay(LOOP_PERIOD_MS);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

