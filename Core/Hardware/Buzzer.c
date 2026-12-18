//
// Created by Ken on 2026/11/22.
//

#include "Buzzer.h"
#include "bsp_delay.h"
#include "cmsis_os2.h"

static uint32_t beep_tick = 0;
static uint16_t beep_ms   = 0;
static uint8_t  beeping   = 0;

void Buzzer_Init(void)
{
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
    Buzzer_Off();   // 上电默认静音
}

void Buzzer_On(void)
{
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 1000);   // 50% 占空比，发声
}

void Buzzer_Off(void)
{
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0);      // 0 占空比，静音
}

/* 任务里必须让出 CPU，调度器启动前（启动提示音）才允许忙等。 */
static void Buzzer_DelayMs(uint32_t ms)
{
    if (osKernelGetState() == osKernelRunning) {
        osDelay(ms);
    } else {
        Delay_ms(ms);
    }
}

void Buzzer_Beep(uint16_t ms)
{
    Buzzer_On();
    Buzzer_DelayMs(ms);
    Buzzer_Off();
}

void Buzzer_Alarm(uint8_t ms ,uint8_t Times) {
    for(uint8_t i=0;i<Times;i++) {
        Buzzer_On();
        Buzzer_DelayMs(ms);
        Buzzer_Off();
        Buzzer_DelayMs(ms);
    }
}
