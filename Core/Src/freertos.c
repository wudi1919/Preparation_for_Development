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
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "rtos_tasks.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for MotorCtrl */
osThreadId_t MotorCtrlHandle;
const osThreadAttr_t MotorCtrl_attributes = {
  .name = "MotorCtrl",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for RC */
osThreadId_t RCHandle;
const osThreadAttr_t RC_attributes = {
  .name = "RC",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for IMU */
osThreadId_t IMUHandle;
const osThreadAttr_t IMU_attributes = {
  .name = "IMU",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Monitor */
osThreadId_t MonitorHandle;
const osThreadAttr_t Monitor_attributes = {
  .name = "Monitor",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for Console */
osThreadId_t ConsoleHandle;
const osThreadAttr_t Console_attributes = {
  .name = "Console",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartMotorCtrl(void *argument);
void StartRC(void *argument);
void StartIMU(void *argument);
void StartMonitor(void *argument);
void StartConsole(void *argument);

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
  Rtos_Objects_Init();
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of MotorCtrl */
  MotorCtrlHandle = osThreadNew(StartMotorCtrl, NULL, &MotorCtrl_attributes);

  /* creation of RC */
  RCHandle = osThreadNew(StartRC, NULL, &RC_attributes);

  /* creation of IMU */
  IMUHandle = osThreadNew(StartIMU, NULL, &IMU_attributes);

  /* creation of Monitor */
  MonitorHandle = osThreadNew(StartMonitor, NULL, &Monitor_attributes);

  /* creation of Console */
  ConsoleHandle = osThreadNew(StartConsole, NULL, &Console_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  static const osThreadAttr_t button_attr = {
    .name = "Button", .stack_size = 256U * 4U, .priority = osPriorityBelowNormal
  };
  if (osThreadNew(Button_Task, NULL, &button_attr) == NULL) Error_Handler();
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartMotorCtrl */
/**
  * @brief  Function implementing the MotorCtrl thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartMotorCtrl */
void StartMotorCtrl(void *argument)
{
  /* USER CODE BEGIN StartMotorCtrl */
  MotorCtrl_Task(argument);
  /* USER CODE END StartMotorCtrl */
}

/* USER CODE BEGIN Header_StartRC */
/**
* @brief Function implementing the RC thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRC */
void StartRC(void *argument)
{
  /* USER CODE BEGIN StartRC */
  RC_Task(argument);
  /* USER CODE END StartRC */
}

/* USER CODE BEGIN Header_StartIMU */
/**
* @brief Function implementing the IMU thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartIMU */
void StartIMU(void *argument)
{
  /* USER CODE BEGIN StartIMU */
  IMU_Task(argument);
  /* USER CODE END StartIMU */
}

/* USER CODE BEGIN Header_StartMonitor */
/**
* @brief Function implementing the Monitor thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMonitor */
void StartMonitor(void *argument)
{
  /* USER CODE BEGIN StartMonitor */
  Monitor_Task(argument);
  /* USER CODE END StartMonitor */
}

/* USER CODE BEGIN Header_StartConsole */
/**
* @brief Function implementing the Console thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartConsole */
void StartConsole(void *argument)
{
  /* USER CODE BEGIN StartConsole */
  Console_Task(argument);
  /* USER CODE END StartConsole */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

