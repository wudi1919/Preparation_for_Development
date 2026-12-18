//
// Created by Ken on 2026/11/22.
//

#ifndef H7_PREPARED_DEVELOPMENT_HW_CONFIG_H
#define H7_PREPARED_DEVELOPMENT_HW_CONFIG_H
#include "stm32h7xx_hal.h"

#include "Mo_Contral_DM.h"

typedef struct {
    uint8_t     can_ch;
    uint8_t     id;
    Mo_DJI_type type;          /* GM6020 / C610 / C620 */

    float spd_kp, spd_ki, spd_kd;      /* 速度环（位置式 PID） */
    float spd_out_max, spd_int_max;    /* 电流/电压指令限幅、积分限幅 */

    float pos_kp, pos_ki, pos_kd;      /* 位置环（增量式 PID） */
    float pos_rpm_max;                 /* 位置环输出 = 目标转速上限 RPM */

    float grav_k, grav_phase;          /* 重力前馈 k·sin(θ+phase)，k 单位=输出单位 */

    uint8_t mode;                      /* DJI_CTRL_POSITION / SPEED / INCREMENT */
    float   target;                    /* 速度=RPM；位置=角度(0~360°)；增量=增量角(°) */
} DJI_Motor_Cfg_t;

typedef struct {
    uint8_t         can_ch;
    uint8_t         idx;
    Mo_DM_Type      type;      /* 型号标识，仅记录用 */
    DM_Encoder_Type enc;       /* 1E / 2E */

    float p_max, v_max, t_max; /* 位置 rad、速度 rad/s、力矩 N·m（均为 ± 量程） */

    float v_lim_dps;           /* 轨迹斜坡最大速度（度/秒） */
    float mit_kp, mit_kd;      /* 电机内部位置环增益（定角度/增量模式用） */

    float grav_k, grav_phase;  /* 重力前馈 k·sin(θ+phase)，k 单位 N·m */

    uint8_t mode;              /* DJI_CTRL_POSITION / SPEED / INCREMENT */
    float   target;            /* 速度=RPM；位置=角度(0~360°)；增量=增量角(°) */
} DM_Motor_Cfg_t;

/* 【配置函数】DJI 初始化，由 Mo_Init 调用 */
void Mo_Init_DJI(void);

/* 【配置函数】达妙电机初始化（协议/量程 + PID + 使能），定义在 HW_Config.c */
void Mo_Init_DM(void);

/* 【配置函数】电机初始化统一入口（DJI + 达妙 + 通道使能），由 MotorCtrl 在启动阶段调用一次 */
void Mo_Init(void);

/* DM 配置表只读访问：供 Console 遥测等读取配置目标。
 * index 从 0 开始；can_ch = 1~3，can_id = 1~8。成功返回 1。 */
uint8_t HW_DM_Config_Get(uint32_t index, uint8_t *can_ch, uint16_t *can_id);
#endif //H7_PREPARED_DEVELOPMENT_HW_CONFIG_H
