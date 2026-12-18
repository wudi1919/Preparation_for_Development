#pragma once
#include <stdint.h>

/* 0~23 按 CAN1~3、ID1~8 排列，24~31 留给其它报警源。 */
#define ALARM_DM_BIT(ci, idx) (1UL << ((ci) * 8U + (idx)))
#define ALARM_DM_MASK 0x00FFFFFFUL

/* 任务上下文调用。每个来源只更新自己负责的位。 */
uint32_t Alarm_Update(uint32_t sources, uint32_t active);
void Alarm_MuteCurrent(void);
void Alarm_ClearAll(void);
uint32_t Alarm_Audible(void);
uint32_t Alarm_Reported(void);