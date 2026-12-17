/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "dma.h"
#include "fdcan.h"
#include "iwdg.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Serial.h"
#include "My_Tim.h"
#include "BMI088driver.h"
#include "Power_Contral.h"
#include "bsp_fdcan.h"
#include "Buzzer.h"
#include "Mo_Contral_DJI.h"
#include "HW_Config.h"
#include "PID_Calculator.h"
#include "bsp_delay.h"
#include "Remote_Control.h"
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

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#include "Mo_Contral_DM.h"

/* 达妙电机 1：CAN1 / ID1 */

/* 演示用：打印达妙电机 1（CAN1 / ID1）的目标角度、实际角度、速度、力矩、错误码 */
static void DM_Demo_Print(void)
{
    DM_Mo_Data *m = &Mo_Setting[0][0];
    float tgt = m->PID_Data.IncStartDeg + m->PID_Data.PosTargetDeg;
    if (m->err != 1) DM_Enable_Motor(1, 1);   /* 未使能（ERR!=1）则重发使能帧 */
    Serial_Printf("DM tgt=%.1f act=%.1f deg vel=%.2f rad/s tor=%.2f Nm err=%u\r\n",
                  tgt,
                  m->pos_multiturn_rad * 57.29578f,
                  m->vel_rads,
                  m->tor_nm,
                  (unsigned)m->err);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();
  MX_SPI2_Init();
  MX_UART7_Init();
  MX_USART10_UART_Init();
  MX_TIM14_Init();
  MX_TIM12_Init();
  MX_IWDG1_Init();
  MX_TIM17_Init();
  /* USER CODE BEGIN 2 */
  /* 总线模式与波特率统一在这里声明，不再依赖 fdcan.c 里 CubeMX 生成的参数。
   * 达妙电机出厂是经典 CAN 1Mbps；要跑 FD 就改成 CAN_FD_BRS + CAN_BR_5M（电机也要同步改）。 */
  bsp_can_switch(&hfdcan1, CAN_CLASS, CAN_BR_1M);   // CAN1：DJI + 达妙
  bsp_can_switch(&hfdcan2, CAN_CLASS, CAN_BR_1M);   // CAN2：达妙
  bsp_can_switch(&hfdcan3, CAN_CLASS, CAN_BR_1M);   // CAN3：达妙
  BMI088_init();    // 初始化 BMI088 传感器
  IMU_Init();       // IMU 初始化（零偏+温度标定 + 四元数初始化）
  My_Tim_Init();    // 启动 1ms 定时器
  Serial_Init();    // 初始化串口（打印调试用）
  Power_Contral(ALL);
  Buzzer_Init();    // 初始化蜂鸣器（默认静音）
  Mo_Init();           // 电机统一初始化：DJI + 达妙 + 通道使能（HW_Config.c）
  Buzzer_Alarm(100,2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 串口调参：收到调参帧就更新 DJI 速度环 PID */
    if (rx_flag) {
        rx_flag = 0;
        UART_Data_Read();
    }

    /* 遥控器链路状态机：0x16 帧在 USART10 中断里已经直接更新 g_rc，
     * 这里只做“超时没收到帧 -> DISCONNECTED”的切换 */
    uint32_t now_ms = HAL_GetTick();
    RemoteControl_Task(now_ms);
    static RC_LinkState_e rc_last_state = RC_STATE_DISCONNECTED;
    if (g_rc.state != rc_last_state) {
        rc_last_state = g_rc.state;
        Serial_Printf("RC %s\r\n", (g_rc.state == RC_STATE_CONNECTED) ? "CONNECTED" : "DISCONNECTED");
    }

    /* ==================== 临时串口测试：验证完删掉这一段 ====================
     * 通过 UART7 调试口（115200 8N1）每 200ms 打印一次解析结果，方便抓串口核对：
     *   RC st=1 fr=123 err=0 lq=100 snr=8 rssi=60,0 link=10
     *   RC ch=992,992,...,992          （CH1..CH16 原始 11bit 值）
     */
    static uint32_t rc_print_tick = 0;
    if ((uint32_t)(now_ms - rc_print_tick) >= 200U) {
        rc_print_tick = now_ms;

        /* 取快照，避免打印到一半时被 USART10 中断更新 */
        __disable_irq();
        RemoteControl_t snap = g_rc;
        __enable_irq();

        Serial_Printf("RC st=%u fr=%lu err=%lu lq=%u snr=%d rssi=%u,%u link=%lu\r\n",
                      (unsigned)snap.state,
                      (unsigned long)snap.frame_count,
                      (unsigned long)snap.crc_error_count,
                      (unsigned)snap.lq,
                      (int)snap.snr,
                      (unsigned)snap.rssi1,
                      (unsigned)snap.rssi2,
                      (unsigned long)snap.link_stats_count);
        Serial_Printf("RC ch=");
        for (uint8_t ch = 0; ch < RC_CHANNEL_COUNT; ch++) {
            Serial_Printf("%u%s", (unsigned)snap.channels[ch],
                          (ch + 1U < RC_CHANNEL_COUNT) ? "," : "\r\n");
        }

        /* 临时调试：USART10 接收统计 + 前 16 个原始字节 */
        Serial_Printf("RCUART by=%lu err=%lu st=%lu rearm=%lu rx=%u cr1=%08lX cr3=%08lX moder=%08lX afr0=%08lX idr=%08lX raw=",
                      (unsigned long)rc_uart_rx_bytes,
                      (unsigned long)rc_uart_rx_errors,
                      (unsigned long)rc_uart_start_status,
                      (unsigned long)rc_uart_rearm_failures,
                      (unsigned)huart10.RxState,
                      (unsigned long)USART10->CR1,
                      (unsigned long)USART10->CR3,
                      (unsigned long)GPIOE->MODER,
                      (unsigned long)GPIOE->AFR[0],
                      (unsigned long)GPIOE->IDR);
        for (uint8_t i = 0; i < rc_uart_last_len; i++) {
            Serial_Printf("%02X", (unsigned)rc_uart_last_bytes[i]);
            if (i + 1U < rc_uart_last_len) Serial_Printf(" ");
        }
        Serial_Printf("\r\n");
    }

    /* 遥测：DJI 每 30ms 一行，达妙每 300ms 一行 */
    static uint32_t print_cnt = 0;
    if (++print_cnt % 3 == 0) {
        PID_PFINT(&C610_stat[0][4].Speed);
    }
    static uint32_t dm_print_cnt = 0;
    if (++dm_print_cnt % 30 == 0) {
        DM_Demo_Print();
    }

    /* 每秒打一次 CAN 接收诊断 */
    static uint32_t dbg_cnt = 0;
    if (++dbg_cnt % 100 == 0) {
        Serial_Printf("DBG evt=%lu ndtr=%lu cr1=%02lX isr=%08lX\r\n",
                      (unsigned long)dbg_rx_evt,
                      (unsigned long)__HAL_DMA_GET_COUNTER(huart7.hdmarx),
                      (unsigned long)UART7->CR1,
                      (unsigned long)UART7->ISR);
    }
    HAL_Delay(10);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 30;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 4;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
