#include "Buzzer.h"

/* 调度器启动后由 Monitor 单独管理。按开始时刻计算相位，避免累积误差。 */
static uint32_t started;
static uint16_t duration;
static uint8_t count;

static void Output(uint8_t on)
{
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, on ? 1000U : 0U);
}

void Buzzer_Init(void)
{
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
    Buzzer_Off();
}

void Buzzer_On(void)  { count = 0; Output(1); }
void Buzzer_Off(void) { count = 0; Output(0); }

static void Start(uint16_t ms, uint8_t times)
{
    started = HAL_GetTick();
    duration = ms;
    count = ms ? times : 0U;
    Output(count != 0U);
}

void Buzzer_Beep(uint16_t ms) { Start(ms, 1U); }
void Buzzer_Alarm(uint8_t ms, uint8_t times) { Start(ms, times); }
uint8_t Buzzer_Busy(void) { return count != 0U; }

void Buzzer_Process(void)
{
    if (!count) return;
    uint32_t phase = (HAL_GetTick() - started) / duration;
    if (phase >= 2U * count) Buzzer_Off();
    else Output((phase & 1U) == 0U);
}