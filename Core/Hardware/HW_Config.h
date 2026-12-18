//
// Created by Ken on 2026/11/22.
//

#ifndef H7_PREPARED_DEVELOPMENT_HW_CONFIG_H
#define H7_PREPARED_DEVELOPMENT_HW_CONFIG_H
#include "stm32h7xx_hal.h"

/* 【配置函数】电机初始化 + PID 参数配置，定义在 HW_Config.c，主函数只调一次 */

/* 【配置函数】电机初始化 + PID 参数配置，定义在 HW_Config.c，主函数只调一次 */
void Mo_Init_DJI(void);

/* 【配置函数】达妙电机初始化（协议/量程 + PID + 使能），定义在 HW_Config.c */
void Mo_Init_DM(void);

/* 【配置函数】电机初始化统一入口（DJI + 达妙 + 通道使能），主函数只调一次 */
void Mo_Init(void);

/* DM 配置表只读访问：按配置定向做链路检查/遥测。
 * index 从 0 开始；can_ch = 1~3，can_id = 1~8。成功返回 1。 */
uint32_t HW_DM_Config_Count(void);
uint8_t HW_DM_Config_Get(uint32_t index, uint8_t *can_ch, uint16_t *can_id);
#endif //H7_PREPARED_DEVELOPMENT_HW_CONFIG_H
