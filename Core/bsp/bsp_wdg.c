//
// 独立看门狗（IWDG1）的低层封装。
// 原来由 TIM14 的 1ms 中断喂狗，现在由 FreeRTOS Monitor 任务调用 bsp_wdg_feed()。
//

#include "bsp_wdg.h"
#include "iwdg.h"
#include "stm32h7xx_hal.h"

void bsp_wdg_init(void)
{
#ifdef DEBUG
    /* 调试时 CPU 停在断点上 IWDG 照样倒计时，一打断点就复位没法调试，
     * 所以 Debug 编译下让 IWDG 跟着内核一起暂停（Release 不影响） */
    __HAL_DBGMCU_FREEZE_IWDG1();
#endif
}

void bsp_wdg_feed(void)
{
    HAL_IWDG_Refresh(&hiwdg1);
}
