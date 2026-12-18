//
// FreeRTOS 底层任务化实现。
//   MotorCtrl : 20ms，电机 PID/轨迹 + 全部 CAN 发送
//   RC        : 事件驱动，USART10 CRSF 解析 + 链路超时
//   IMU       : 100ms，BMI088 读取 + 姿态解算
//   Monitor   : 100ms，喂 IWDG
//   Console   : 10ms 轮询，UART7 调参解析 + 遥测打印
//
// 任务名、优先级、栈大小在 .ioc 的 FreeRTOS.Tasks01 中配置，由 CubeMX 生成创建代码。
//

#include "rtos_tasks.h"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

#include "main.h"
#include "Serial.h"
#include "usart.h"
#include "dma.h"
#include "PID_Calculator.h"
#include "Mo_Contral_DJI.h"
#include "Mo_Contral_DM.h"
#include "Remote_Control.h"
#include "bsp_wdg.h"
#include "BMI088driver.h"
#include "imu_quaternion.h"
#include "HW_Config.h"
#include "Buzzer.h"

/* DM 失效报警节奏：Buzzer_Alarm 内部响/停各 100ms，共 4 次，之后停顿。 */
#define DM_ALARM_BEEP_MS     100U
#define DM_ALARM_BEEP_TIMES  4U
#define DM_ALARM_PAUSE_MS    500U

/* ---------------- 电机命令队列 ---------------- */
typedef struct {
    uint8_t dji_type;
    uint8_t id;
    uint8_t can_ch;
    float kp;
    float ki;
    float kd;
    float out_max;
    float int_max;
} MotorPidConfigCmd_t;

static osMessageQueueId_t motor_cmd_q = NULL;

void Rtos_Objects_Init(void)
{
    motor_cmd_q = osMessageQueueNew(8U, sizeof(MotorPidConfigCmd_t), NULL);
    if (motor_cmd_q == NULL) {
        Error_Handler();
    }
}

int MotorCtrl_RequestPidConfig(uint8_t dji_type, uint8_t id, uint8_t can_ch,
                               float kp, float ki, float kd,
                               float out_max, float int_max)
{
    if (motor_cmd_q == NULL) {
        return -1;
    }

    MotorPidConfigCmd_t cmd;
    cmd.dji_type = dji_type;
    cmd.id       = id;
    cmd.can_ch   = can_ch;
    cmd.kp       = kp;
    cmd.ki       = ki;
    cmd.kd       = kd;
    cmd.out_max  = out_max;
    cmd.int_max  = int_max;

    return (osMessageQueuePut(motor_cmd_q, &cmd, 0U, 0U) == osOK) ? 0 : -1;
}

/* 只在 MotorCtrl 任务上下文中调用。 */
static void MotorCtrl_ApplyPidConfig(const MotorPidConfigCmd_t *cmd)
{
    if (cmd->can_ch == 0U || cmd->can_ch > 3U || cmd->id == 0U || cmd->id > 8U) {
        return;
    }

    Mo_PID_Data *stat = NULL;
    switch (cmd->dji_type) {
        case GM6020: stat = &GM6020_stat[cmd->can_ch - 1U][cmd->id - 1U]; break;
        case C610:   stat = &C610_stat[cmd->can_ch - 1U][cmd->id - 1U];   break;
        case C620:   stat = &C620_stat[cmd->can_ch - 1U][cmd->id - 1U];   break;
        default:     return;
    }

    PID_config(&stat->Speed, cmd->kp, cmd->ki, cmd->kd, cmd->out_max, cmd->int_max);
}

/* ---------------- DM 链路监视 ----------------
 * 按 HW_Config 的 DM 配置表逐个目标检查（每 20ms 调一次）：
 *   1) 超过 DM_LINK_TIMEOUT_MS 没有收到 ERR=1（已使能）反馈 -> 补发一次使能；
 *   2) 补发后仍超过一个窗口没有 ERR=1 反馈 -> 置电机失效标志（锁存）。
 * 注意不是看到任意反馈就算成功；DM 在无反馈/回复写 ERR=0 时都不算使能确认。
 */
static void DM_LinkCheck(void)
{
    uint32_t now = HAL_GetTick();

    for (uint32_t i = 0U; i < HW_DM_Config_Count(); i++) {
        uint8_t can_ch;
        uint16_t motor_id;
        if (!HW_DM_Config_Get(i, &can_ch, &motor_id)) continue;

        DM_Mo_Data *m = &Mo_Setting[can_ch - 1U][motor_id - 1U];

        if (!m->link_started) {
            m->link_started = 1U;
            m->last_en_fb_tick = now;
        }
        if (m->link_fault) continue;

        if ((uint32_t)(now - m->last_en_fb_tick) >= DM_LINK_TIMEOUT_MS) {
            if (!m->link_retry_sent) {
                DM_Enable_Motor(can_ch, motor_id);
                m->link_retry_sent = 1U;
                m->last_en_fb_tick = now;   /* 开始等待补发后的 ERR=1 确认 */
            } else {
                m->link_fault = 1U;
                g_dm_motor_fault = 1U;
            }
        }
    }
}

/* ---------------- MotorCtrl 任务 ----------------
 * 替代原 TIM17 20ms 中断回调，并接管所有 CAN 发送。
 * 本任务不做串口打印、不阻塞在锁上。
 */
void MotorCtrl_Task(void *argument)
{
    (void)argument;

    uint32_t wake_tick = osKernelGetTickCount();

    for (;;) {
        /* 1. 消费命令队列：当前仅承接串口 PID 调参，以后可扩展 */
        MotorPidConfigCmd_t cmd;
        while (osMessageQueueGet(motor_cmd_q, &cmd, NULL, 0U) == osOK) {
            MotorCtrl_ApplyPidConfig(&cmd);
        }

        /* 2. DM 链路监视：补发最多一次，仍未确认则置失效标志 */
        DM_LinkCheck();

        /* 3. 原 TIM17 回调内容：PID + CAN 发送 */
        Mo_Time_Callback_DJI();
        Mo_Time_Callback_DM();

        wake_tick += pdMS_TO_TICKS(20U);
        osDelayUntil(wake_tick);
    }
}

/* ---------------- RC 任务 ----------------
 * USART10 的 CRSF 字节流已经在中断里写入 stream buffer，
 * 这里阻塞取字节并解析，同时维护链路超时状态。
 */
void RC_Task(void *argument)
{
    (void)argument;

    for (;;) {
        RemoteControl_ReceiveAndParse(10U);
        RemoteControl_Task(HAL_GetTick());
    }
}

/* ---------------- IMU 任务 ----------------
 * 替代原 TIM14 的 100ms 分支。
 */
void IMU_Task(void *argument)
{
    (void)argument;

    uint32_t wake_tick = osKernelGetTickCount();

    for (;;) {
        float gyro[3];
        float accel[3];
        float temp;

        BMI088_read(gyro, accel, &temp);
        IMU_Gyro_Compensate(gyro, temp);
        IMU_Quat_Update(&imu.quat,
                        gyro[0], gyro[1], gyro[2],
                        accel[0], accel[1], accel[2]);
        IMU_Quat_ToEuler(&imu.quat, &imu.angle);

        wake_tick += pdMS_TO_TICKS(100U);
        osDelayUntil(wake_tick);
    }
}

/* ---------------- Monitor 任务 ----------------
 * 替代原 TIM14 的喂狗分支。初始化阶段由 main 显式喂狗过渡到调度器启动。
 * FreeRTOS 下 main 的 while(1) 不再执行，因此把原定放在 main 中的
 * DM 电机失效检测/蜂鸣器报警放到这个系统监控任务里。
 */
void Monitor_Task(void *argument)
{
    (void)argument;

    for (;;) {
        if (g_dm_motor_fault) {
            /* 蜂鸣器连续响 4 次（Buzzer_Alarm 任务内用 osDelay），再停顿后检查下一次 */
            bsp_wdg_feed();
            Buzzer_Alarm(DM_ALARM_BEEP_MS, DM_ALARM_BEEP_TIMES);
            osDelay(DM_ALARM_PAUSE_MS);
            bsp_wdg_feed();
            continue;
        }

        bsp_wdg_feed();
        osDelay(100U);
    }
}

/* ---------------- Console/Telemetry 任务 ----------------
 * UART7 调参帧解析在 Serial_RxPoll() 中完成，调参请求入 motor_cmd_q；
 * 遥测只读取电机状态，不直接写电机状态，也不发送 CAN。
 */
static void Console_PrintDjiSpeed(void)
{
    PID_Data snap;
    taskENTER_CRITICAL();
    snap = C610_stat[0][4].Speed;
    taskEXIT_CRITICAL();

    PID_PFINT(&snap);
}

static void Console_PrintDmDemo(void)
{
    uint8_t can_ch;
    uint16_t motor_id;
    float inc_start_deg;
    float pos_target_deg;
    float pos_multiturn_rad;
    float vel_rads;
    float tor_nm;
    uint8_t err;

    /* 取配置表第一个 DM 电机；没有配置就不打印，不再固定看 CAN1/ID1 */
    if (!HW_DM_Config_Get(0U, &can_ch, &motor_id)) {
        return;
    }

    taskENTER_CRITICAL();
    const DM_Mo_Data *m = &Mo_Setting[can_ch - 1U][motor_id - 1U];
    inc_start_deg    = m->PID_Data.IncStartDeg;
    pos_target_deg   = m->PID_Data.PosTargetDeg;
    pos_multiturn_rad = m->pos_multiturn_rad;
    vel_rads         = m->vel_rads;
    tor_nm           = m->tor_nm;
    err              = m->err;
    taskEXIT_CRITICAL();

    Serial_Printf("DM tgt=%.1f act=%.1f deg vel=%.2f rad/s tor=%.2f Nm err=%u\r\n",
                  inc_start_deg + pos_target_deg,
                  pos_multiturn_rad * 57.29578f,
                  vel_rads,
                  tor_nm,
                  (unsigned)err);
}

void Console_Task(void *argument)
{
    (void)argument;

    uint32_t print_cnt = 0U;
    uint32_t dm_print_cnt = 0U;
    uint32_t dbg_cnt = 0U;

    for (;;) {
        /* UART7 调参帧解析 + 重新武装 DMA */
        Serial_RxPoll();

        /* 遥测：DJI 每 30ms 一行，达妙每 300ms 一行 */
        if (++print_cnt % 3U == 0U) {
            Console_PrintDjiSpeed();
        }
        if (++dm_print_cnt % 30U == 0U) {
            Console_PrintDmDemo();
        }

        /* 每秒打一次 CAN 接收诊断 */
        if (++dbg_cnt % 100U == 0U) {
            Serial_Printf("DBG evt=%lu ndtr=%lu cr1=%02lX isr=%08lX\r\n",
                          (unsigned long)dbg_rx_evt,
                          (unsigned long)__HAL_DMA_GET_COUNTER(huart7.hdmarx),
                          (unsigned long)UART7->CR1,
                          (unsigned long)UART7->ISR);
        }

        osDelay(10U);
    }
}
