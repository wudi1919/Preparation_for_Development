//
// FreeRTOS 底层任务化实现。
//   MotorCtrl : 20ms，电机 PID/轨迹 + 全部 CAN 发送
//   RC        : 1ms 非阻塞读取，USART10 CRSF 解析 + 链路超时
//   IMU       : 5ms，BMI088 读取 + 姿态解算
//   Monitor   : 20ms 推进蜂鸣器，100ms 喂 IWDG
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
#include "Alarm.h"
#include "Power_Contral.h"
#include "bsp_delay.h"

static volatile uint8_t imu_calibrated;
static volatile uint8_t motors_initialized;
static volatile uint8_t startup_complete;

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

/* ---------------- MotorCtrl 任务 ----------------
 * 替代原 TIM17 20ms 中断回调，并接管所有 CAN 发送。
 * 本任务不做串口打印、不阻塞在锁上。
 * DM 链路监视已并入 Mo_Time_Callback_DM() 的现有电机遍历，不额外扫表。
 */
void MotorCtrl_Task(void *argument)
{
    (void)argument;

    uint32_t wake_tick = osKernelGetTickCount();
    const uint32_t boot_tick = wake_tick;

    for (;;) {
        /* 保留标定、上电使能、两声提示、周期控制的先后顺序。
         * IMU 故障不能永久阻止独立电机通道启动。 */
        if (!motors_initialized && (imu_calibrated || BSP_Elapsed(wake_tick, boot_tick, pdMS_TO_TICKS(1600U)))) {
            Power_Contral(ALL);
            Mo_Init();
            motors_initialized = 1;
        }
        if (!startup_complete) {
            WDG_Heartbeat(WDG_MOTOR);
            wake_tick += pdMS_TO_TICKS(20U);
            osDelayUntil(wake_tick);
            continue;
        }
        /* 1. 消费命令队列：当前仅承接串口 PID 调参，以后可扩展 */
        MotorPidConfigCmd_t cmd;
        while (osMessageQueueGet(motor_cmd_q, &cmd, NULL, 0U) == osOK) {
            MotorCtrl_ApplyPidConfig(&cmd);
        }

        /* 2. 原 TIM17 回调内容：PID + CAN 发送。
         *    DM 链路监视在 Mo_Time_Callback_DM() 的电机遍历里顺带完成。 */
        Mo_Time_Callback_DJI();
        Mo_Time_Callback_DM();
        WDG_Heartbeat(WDG_MOTOR);

        wake_tick += pdMS_TO_TICKS(20U);
        osDelayUntil(wake_tick);
    }
}

/* ---------------- RC 任务 ----------------
 * USART10 的 CRSF 字节流已经在中断里写入 stream buffer，
 * 这里每个 tick 非阻塞取字节并解析，同时维护链路超时状态。
 */
void RC_Task(void *argument)
{
    (void)argument;

    RemoteControl_Init();
    for (;;) {
        RemoteControl_ReceiveAndParse(0U);
        RemoteControl_Task(HAL_GetTick());
        WDG_Heartbeat(WDG_RC);
        osDelay(1U);
    }
}

/* 1ms 推进 SPI 状态，标定时 2ms 一个样本，正常时 5ms 一个样本。 */
_Static_assert(configTICK_RATE_HZ == 1000U && 1000U % IMU_SAMPLE_HZ == 0U,
               "IMU polling requires a 1ms tick and integral sample period");

void IMU_Task(void *argument)
{
    (void)argument;
    bmi088_real_data_t data = {0};
    IMU_Init();
    BMI088_Start(osKernelGetTickCount());
    for (;;) {
        uint32_t period = imu_calibrated ? 1000U / IMU_SAMPLE_HZ : 2U;
        if (BMI088_Poll(osKernelGetTickCount(), period, &data)) {
            if (!imu_calibrated) {
                imu_calibrated = IMU_CalibrateSample(data.gyro, data.temp);
            } else {
                IMU_Gyro_Compensate(data.gyro, data.temp);
                IMU_Quat_Update(&imu.quat, data.gyro[0], data.gyro[1], data.gyro[2],
                                data.accel[0], data.accel[1], data.accel[2]);
                IMU_Quat_ToEuler(&imu.quat, &imu.angle);
            }
        }
        WDG_Heartbeat(WDG_IMU);
        osDelay(1U);
    }
}

void Monitor_Task(void *argument)
{
    (void)argument;
    uint32_t last_alarm = 0;
    uint8_t startup_started = 0, alarm_started = 0;
    const uint32_t cycle = 2U * DM_ALARM_BEEP_MS * DM_ALARM_BEEP_TIMES + DM_ALARM_PAUSE_MS;

    for (;;) {
        uint32_t now = HAL_GetTick();
        Buzzer_Process();
        WDG_Monitor_Check();
        if (motors_initialized && !startup_started) {
            Buzzer_Alarm(100U, 2U);
            startup_started = 1;
        } else if (startup_started && !startup_complete) {
            if (!Buzzer_Busy()) {
                startup_complete = 1;
                Buzzer_StartMusic();
            }
        } else if (startup_complete) {
            if (!Alarm_Audible()) {
                if (alarm_started) Buzzer_Off();
                alarm_started = 0;
            } else if (!Buzzer_Busy() && (!alarm_started || BSP_Elapsed(now, last_alarm, cycle))) {
                Buzzer_Alarm(DM_ALARM_BEEP_MS, DM_ALARM_BEEP_TIMES);
                last_alarm = now;
                alarm_started = 1;
            }
        }
        osDelay(pdMS_TO_TICKS(20U));
    }
}
/* ---------------- Console/Telemetry 任务 ----------------
 * UART7 调参帧解析在 Serial_RxPoll() 中完成，调参请求入 motor_cmd_q；
 * 遥测只读取电机状态，不直接写电机状态，也不发送 CAN。
 */
static void Console_PrintDjiSpeed(void)
{
    /* Console 显示调试目标 CAN1/ID5，类型按配置表选择 C610 或 C620 */
    uint8_t pid_type = Mo_Get_C610C620_Type(1U, 5U);
    const Mo_PID_Data *stat;
    if (pid_type == C610) {
        stat = &C610_stat[0][4];
    } else if (pid_type == C620) {
        stat = &C620_stat[0][4];
    } else {
        return;
    }

    PID_Data snap;
    taskENTER_CRITICAL();
    snap = stat->Speed;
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

    Serial_Init();
    WDG_ReportReset();
    uint32_t reported = 0;
    uint32_t print_cnt = 0U;
    uint32_t dm_print_cnt = 0U;
    uint32_t dbg_cnt = 0U;

    for (;;) {
        /* UART7 调参帧解析和收发恢复 */
        Serial_RxPoll();
        uint32_t warnings = wdg_console_timeouts;
        if (warnings != reported) {
            Serial_Printf("[WDG] Console timeout 1000 ms, count=%lu\r\n", (unsigned long)warnings);
            reported = warnings;
        }
        if (!startup_complete) {
            WDG_Heartbeat(WDG_CONSOLE);
            osDelay(10U);
            continue;
        }

        /* 遥测：DJI 每 30ms 一行，达妙每 300ms 一行 */
        if (++print_cnt % 3U == 0U) {
            Console_PrintDjiSpeed();
        }
        if (++dm_print_cnt % 30U == 0U) {
            Console_PrintDmDemo();
        }

        /* 每秒打印 UART7 接收诊断 */
        if (++dbg_cnt % 100U == 0U) {
            Serial_Printf("DBG evt=%lu ndtr=%lu cr1=%02lX isr=%08lX\r\n",
                          (unsigned long)dbg_rx_evt,
                          (unsigned long)__HAL_DMA_GET_COUNTER(huart7.hdmarx),
                          (unsigned long)UART7->CR1,
                          (unsigned long)UART7->ISR);
        }

        WDG_Heartbeat(WDG_CONSOLE);
        osDelay(10U);
    }
}
