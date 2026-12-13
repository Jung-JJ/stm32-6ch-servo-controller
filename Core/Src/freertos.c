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
#define JOINT_COUNT       6U
#define SERVO_CENTER_US 1500U
#define SERVO_STEP_US     10U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
volatile uint32_t debugCount = 0;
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
  const uint32_t channels[JOINT_COUNT] = {
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3,
    TIM_CHANNEL_4, TIM_CHANNEL_1, TIM_CHANNEL_2
  };
  TIM_HandleTypeDef *timers[JOINT_COUNT] = {
    &htim2, &htim2, &htim2, &htim2, &htim3, &htim3
  };
  uint16_t current_us[JOINT_COUNT] = {
    SERVO_CENTER_US, SERVO_CENTER_US, SERVO_CENTER_US,
    SERVO_CENTER_US, SERVO_CENTER_US, SERVO_CENTER_US
  };
  uint16_t target_us[JOINT_COUNT] = {
    SERVO_CENTER_US, SERVO_CENTER_US, SERVO_CENTER_US,
    SERVO_CENTER_US, SERVO_CENTER_US, SERVO_CENTER_US
  };
  CAN_RxHeaderTypeDef rx_header;
  CAN_TxHeaderTypeDef tx_header = {0};
  uint8_t rx_data[8];
  uint32_t tx_mailbox;
  uint32_t led_ticks = 0;
  uint32_t rx_led_ticks = 0;

  tx_header.StdId = 0x101U;
  tx_header.IDE = CAN_ID_STD;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = JOINT_COUNT;
  tx_header.TransmitGlobalTime = DISABLE;

  /* Standard CAN ID 0x100, DLC 6: theta1..theta6 as integer degrees.
     Theta1..5: 0..180. Gripper theta6: 90..180 only. */
  for(;;)
  {
    while (HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0) > 0U)
    {
      if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
      {
        break;
      }
      if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA ||
          rx_header.StdId != 0x100U || rx_header.DLC != JOINT_COUNT)
      {
        continue;
      }

      uint8_t valid = 1U;
      for (uint32_t i = 0; i < JOINT_COUNT; ++i)
      {
        if (rx_data[i] > 180U || (i == 5U && rx_data[i] < 90U))
        {
          valid = 0U;
        }
      }
      if (valid != 0U)
      {
        rx_led_ticks = 100U; /* Solid LED for 2 s after a valid command. */
        led_ticks = 0U;
        for (uint32_t i = 0; i < JOINT_COUNT; ++i)
        {
          target_us[i] = (uint16_t)(1000U +
                           ((uint32_t)rx_data[i] * 1000U) / 180U);
        }
        /* Echo accepted angles on 0x101 so the PC can confirm MCU reception. */
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0U)
        {
          (void)HAL_CAN_AddTxMessage(&hcan, &tx_header, rx_data, &tx_mailbox);
        }
      }
    }

    for (uint32_t i = 0; i < JOINT_COUNT; ++i)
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

    debugCount++;
    if (rx_led_ticks > 0U)
    {
      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
      --rx_led_ticks;
    }
    else if (++led_ticks >= 25U)
    {
      led_ticks = 0U;
      HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_1);
    }
    osDelay(20);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

