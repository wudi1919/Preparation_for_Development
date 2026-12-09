//
// Created by Ken on 2026/11/22.
//

#ifndef H7_PREPARED_DEVELOPMENT_MY_TIM_H
#define H7_PREPARED_DEVELOPMENT_MY_TIM_H

#include "tim.h"
#include "imu_quaternion.h"

/* 所有定时器的启动都放这里（CubeMX 已经在 MX_TIMx_Init 里配好 PSC/ARR/NVIC）。
 *
 * 以后加新定时器：
 *   1. CubeMX 里配置新定时器（含 NVIC 中断）并重新生成；
 *   2. 在 My_Tim_Init() 里加一句 HAL_TIM_xxx_Start_IT(&htimX)；
 *   3. 在 HAL_TIM_PeriodElapsedCallback() 里加对应的 if 分支。
 */
void My_Tim_Init(void);

/* ==================== 独立看门狗（IWDG1）====================
 * 参数在 H7_prepared_Development.ioc 里配（Prescaler=32、Reload=1999 → 约 2s 超时），
 * 由 CubeMX 生成 MX_IWDG1_Init() / hiwdg1；喂狗逻辑只在本文件的 1ms 中断里做，
 * 不要在别的文件里随手写 HAL_IWDG_Refresh()。
 *
 * 注意：在定时器中断里喂狗，能兜住死机/硬件错误（HardFault 后不再有中断 → 不喂 → 复位），
 * 但兜不住"中断正常、主循环卡死"的情况。以后要连这种情况一起兜：在 main 的 while(1) 里
 * 更新一个心跳时间戳，这里喂狗前先判断心跳是否还在窗口内，过期就不喂、让 IWDG 复位。
 */
void My_WDG_Feed(void);

#endif //H7_PREPARED_DEVELOPMENT_MY_TIM_H
