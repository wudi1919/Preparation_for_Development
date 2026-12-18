//
// FreeRTOS 任务实现与对象初始化。
// 按键任务在 RTOS_THREADS 创建，其余任务由 CubeMX 根据 .ioc 的 FreeRTOS.Tasks01 创建；
// 这里只放任务体、电机命令队列和对外接口。
//

#ifndef H7_PREPARED_DEVELOPMENT_RTOS_TASKS_H
#define H7_PREPARED_DEVELOPMENT_RTOS_TASKS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 在调度器启动前由 MX_FREERTOS_Init() 的 RTOS_QUEUES 区调用，创建队列等内核对象。 */
void Rtos_Objects_Init(void);

/* 串口调参帧 -> 电机控制任务：只入队，不直接改电机状态。返回 0 成功。 */
int MotorCtrl_RequestPidConfig(uint8_t dji_type, uint8_t id, uint8_t can_ch,
                               float kp, float ki, float kd,
                               float out_max, float int_max);

/* 以下任务体由 CubeMX 生成的 StartXxx() 入口调用。 */
void MotorCtrl_Task(void *argument);
void RC_Task(void *argument);
void IMU_Task(void *argument);
void Monitor_Task(void *argument);
void Console_Task(void *argument);
void Button_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* H7_PREPARED_DEVELOPMENT_RTOS_TASKS_H */
