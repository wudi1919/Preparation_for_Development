//
// Created by Ken on 2026/11/22.
//

#include "My_Tim.h"
#include "iwdg.h"
#include "BMI088driver.h"
#include "Mo_Contral_DJI.h"
#include "Mo_Contral_DM.h"

/* ==================== 看门狗参数 ====================
 * IWDG1 的 Prescaler / Reload 在 H7_prepared_Development.ioc 里配：
 *   LSI 32kHz / 32 = 1kHz → Reload 1999 ⇒ 约 2s 超时（LSI 有 ±10% 左右偏差）
 * 这里只负责按时喂狗，改超时请去 CubeMX 里改，不要手改 iwdg.c。 */
#define MY_WDG_FEED_MS      10u    /* 喂狗周期：10ms，远小于 2s 超时 */

static uint32_t s_wdg_cnt = 0;     /* 1ms 计数，用于把 1ms 分频成 10ms */

/* ==================== 定时器启动 ==================== */
void My_Tim_Init(void)
{
#ifdef DEBUG
    /* 调试时 CPU 停在断点上 IWDG 照样倒计时，一打断点就复位没法调试，
     * 所以 Debug 编译下让 IWDG 跟着内核一起暂停（Release 不影响） */
    __HAL_DBGMCU_FREEZE_IWDG1();
#endif

    /* TIM14：1ms（1kHz）周期定时器
     * PSC=239 / ARR=999 → 240MHz / 240 / 1000 = 1kHz，NVIC 已由 CubeMX 配好 */
    HAL_TIM_Base_Start_IT(&htim14);
    HAL_TIM_Base_Start_IT(&htim17);   // TIM17：电机控制周期回调（见 Mo_Contral_DJI.c 的 Mo_Time_Callback_DJI）

    /* 以后加更多定时器在这里接着 start，例如：
     * HAL_TIM_Base_Start_IT(&htim2);
     */
}

/* ==================== 看门狗喂狗 ==================== */
/* 所有喂狗最终都走这个函数：平时由下面的 1ms 中断自动调用；
 * 如果以后某段初始化里有几十上百毫秒的阻塞（比如另一颗传感器标定），
 * 可以在那段代码里手动补一次 My_WDG_Feed()。 */
void My_WDG_Feed(void)
{
    HAL_IWDG_Refresh(&hiwdg1);
}

/* ==================== 定时器周期回调 ====================
 * 所有定时器的溢出中断都会进这里，按 htim->Instance 分发。
 * 注意：这个函数全局只能有一份，以后所有定时器的周期任务都写在这里。 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static uint32_t cnt_1ms = 0;   // 1ms 计数，做软件分频用

    if (htim->Instance == TIM14)
    {
        /* 看门狗：1ms 中断里软件分频，每 10ms 喂一次 */
        if (++s_wdg_cnt >= MY_WDG_FEED_MS)
        {
            s_wdg_cnt = 0;
            My_WDG_Feed();
        }

        /* 软件分频：1ms → 100ms（10Hz） */
        if (++cnt_1ms >= 100)
        {
            cnt_1ms = 0;

            float gyro[3], accel[3], temp;

            BMI088_read(gyro, accel, &temp);
            IMU_Gyro_Compensate(gyro, temp);   // 零偏 + 温度补偿

            IMU_Quat_Update(&imu.quat, gyro[0], gyro[1], gyro[2],
                            accel[0], accel[1], accel[2]);
            IMU_Quat_ToEuler(&imu.quat, &imu.angle);
        }
    }
    if (htim->Instance == TIM17) {
        /* 电机控制周期回调：PID 计算 + CAN 发送，封装在 Mo_Contral_DJI.c */
        Mo_Time_Callback_DJI();
        /* 达妙电机周期回调：PID 计算 + MIT 打包发送，封装在 Mo_Contral_DM.c */
        Mo_Time_Callback_DM();
    }

}
