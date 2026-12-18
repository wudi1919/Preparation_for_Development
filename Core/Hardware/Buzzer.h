//
// Created by Ken on 2026/11/22.
//

#ifndef H7_PREPARED_DEVELOPMENT_BUZZER_H
#define H7_PREPARED_DEVELOPMENT_BUZZER_H

#include "tim.h"

/* 无源蜂鸣器：TIM12_CH2（PB15）PWM 驱动
 * 占空比 > 0 响，= 0 静音 */

void Buzzer_Init(void);
void Buzzer_StartMusic(void);
void Buzzer_On(void);
void Buzzer_Off(void);

/* 立即返回。Monitor 周期推进，最后一段静音结束后 Busy 清零。 */
void Buzzer_Beep(uint16_t ms);
void Buzzer_Alarm(uint8_t ms, uint8_t times);
void Buzzer_Process(void);
uint8_t Buzzer_Busy(void);
#endif