//
// Created by Ken on 2026/11/22.
//

#ifndef H7_PREPARED_DEVELOPMENT_MO_CONTRAL_DJI_H
#define H7_PREPARED_DEVELOPMENT_MO_CONTRAL_DJI_H
#include"Overall_Struct.h"

/* DJI 电机 CAN 帧 ID
 * 这里都使用电流控制，如果需要使用电压控制自行更改标识符
 * CALLBACK 是基地址，后续按电机 id 进行偏移
 * 命令帧每帧带 4 台：ID1~4 一帧、ID5~8 一帧。
 * C610 与 C620 的帧 ID 相同，可以按 ID 任意混装；同一 ID 只能挂一台。 */
#define GM6020_IDE_CH1  0X1FE
#define GM6020_IDE_CH2  0X2FE
#define GM6020_CALLBACK 0x204

#define C610_IDE_CH1    0x200
#define C610_IDE_CH2    0x1FF
#define C610_CALLBACK   0x200

#define C620_IDE_CH1    0X200
#define C620_IDE_CH2    0X1FF
#define C620_CALLBACK   0x200

/* 电机控制周期回调：由 MotorCtrl 任务调用，做 PID 计算 + CAN 发送。
 * 其他 CAN 通道的配置方法见函数内注释。 */
void Mo_Time_Callback_DJI(void);

/* 登记 GM6020 或选择 C610/C620 类型。
 * 同一路 CAN 的每个 ID 可独立选择，C610 与 C620 可混装。 */
void Mo_Select_DJI(uint8_t Can_Ch, uint8_t id, uint8_t type);

uint8_t Mo_DJI_IsConfigured(uint8_t type, uint8_t id, uint8_t ch);

/* 查询某路 CAN、某个 ID 的 C610/C620 类型；返回 C610/C620，未配置返回 0 */
uint8_t Mo_Get_C610C620_Type(uint8_t Can_Ch, uint8_t id);

/* 设置某个电机的电流指令，写入对应的 Tx 缓冲 */
void Mo_Set_current_DJI(uint8_t type, uint8_t id, int16_t current, uint8_t can_Ch);

/* 把指定 CAN 通道的 Tx 缓冲按标识符发送出去 */
void Mo_Callback_DJI(uint8_t Can_Ch, uint8_t GM6020_Ch, uint8_t C620_And_C610_Ch);

/* 速度环 PID：目标转速 → PID 计算 → 电流写入 Tx 缓冲（会切到速度环模式） */
void Mo_PID_Speed_Control_DJI(uint8_t type, uint8_t id, int16_t Speed, uint8_t can_Ch);

/* 设置控制模式：DJI_CTRL_POSITION / DJI_CTRL_SPEED / DJI_CTRL_INCREMENT */
void Mo_Set_CtrlMode_DJI(uint8_t type, uint8_t id, uint8_t mode, uint8_t can_Ch);

/* 绝对位置控制：转到 0~360° 目标角（取最短路径），进入位置环模式 */
void Mo_PID_Position_Control_DJI(uint8_t type, uint8_t id, float angle_deg, uint8_t can_Ch);

/* 相对增量角度控制：以当前位置为起点转 delta_deg（度，可超 360），进入增量模式 */
void Mo_PID_Increment_Control_DJI(uint8_t type, uint8_t id, float delta_deg, uint8_t can_Ch);

/* ---------------- 精确增量运动（推荐用法） ----------------
 * 底层统一做梯形规划、到位锁定、堵转保护，适合“转 N 圈停住并保持”的场合。
 * 支持全部 DJI 电机类型（GM6020 / C610 / C620），语义相同。
 * 状态：0=空闲，1=运动中，2=已到位保持，3=堵转已卸力 */
typedef enum {
    MO_MOVE_IDLE = 0,
    MO_MOVE_RUN,
    MO_MOVE_HOLD,
    MO_MOVE_STALL
} Mo_MoveState_t;

/* 绝对多圈目标：target_deg 以“上电多圈计数”为基准，可超过 360°
 * 例如 target=24480 表示正转 68 圈，与当前误差无关，天然不累积 */
void Mo_Move_Absolute(uint8_t type, uint8_t id, float target_deg, float v_limit_RPM, uint8_t can_Ch);

/* 相对运动：内部换算成“当前多圈角 + delta”，再走绝对目标 */
void Mo_Move_Relative(uint8_t type, uint8_t id, float delta_deg, float v_limit_RPM, uint8_t can_Ch);

/* 查询运动状态；remain_deg 返回剩余角度（可为 NULL） */
uint8_t Mo_Move_Status(uint8_t type, uint8_t id, float *remain_deg, uint8_t can_Ch);

/* 配置位置环（增量式 PID），OutMax 为目标转速上限（RPM） */
void Mo_PID_Position_Config_DJI(uint8_t type, uint8_t id, float kp, float ki, float kd, float out_max, uint8_t can_Ch);

/* 配置重力前馈：F = k * sin(角度 + phase_deg)（加在力矩上，度） */
void Mo_Set_Gravity_FF_DJI(uint8_t type, uint8_t id, float k, float phase_deg, uint8_t can_Ch);

/* 周期回调：跑速度环 PID 并发送。
 * 第 2/3 个参数只选发送哪一组 ID（1~4 或 5~8），
 * C610/C620 的具体类型由每个 ID 的类型表决定。 */
void Mo_PID_Callbakc_DJI(uint8_t Can_Ch, uint8_t GM6020_Ch, uint8_t C620_And_C610_Ch);

/* 反馈状态数组（由 Can_Data_Processing_DJI 写入转速/角度） */
extern Mo_PID_Data GM6020_stat[3][8];
extern Mo_PID_Data C620_stat[3][8];
extern Mo_PID_Data C610_stat[3][8];
/* [CAN通道-1][电机ID-1] = C610/C620；0 表示该 ID 未配置 C610/C620 */
extern uint8_t DJI_C610C620_Type[3][8];

#endif //H7_PREPARED_DEVELOPMENT_MO_CONTRAL_DJI_H
