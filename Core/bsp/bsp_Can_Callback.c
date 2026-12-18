//
// Created by Ken on 2026/11/25.
//

#include "bsp_Can_Callback.h"
#include "Overall_Struct.h"
#include "HW_Config.h"
#include "Mo_Contral_DJI.h"
#include "Mo_Contral_DM.h"

#include <stdint.h>

/* ==================== 通道级使能 ====================
 * 下标 0~2 对应 CAN1~3。关闭后：反馈解析、PID 计算、报文发送全部跳过。 */
static volatile uint8_t dji_ch_en[3] = {0, 0, 0};
static volatile uint8_t dm_ch_en[3]  = {0, 0, 0};

void DJI_Can_Enabel(uint8_t can_ch1, uint8_t can_ch2, uint8_t can_ch3)
{
    dji_ch_en[0] = can_ch1 ? 1u : 0u;
    dji_ch_en[1] = can_ch2 ? 1u : 0u;
    dji_ch_en[2] = can_ch3 ? 1u : 0u;
}

void DMI_Can_Enabel(uint8_t can_ch1, uint8_t can_ch2, uint8_t can_ch3)
{
    dm_ch_en[0] = can_ch1 ? 1u : 0u;
    dm_ch_en[1] = can_ch2 ? 1u : 0u;
    dm_ch_en[2] = can_ch3 ? 1u : 0u;
}

uint8_t DJI_Can_IsEnabled(uint8_t can_ch)
{
    if (can_ch < 1 || can_ch > 3) return 0;
    return dji_ch_en[can_ch - 1];
}

uint8_t DM_Can_IsEnabled(uint8_t can_ch)
{
    if (can_ch < 1 || can_ch > 3) return 0;
    return dm_ch_en[can_ch - 1];
}

/* 转速一阶低通滤波系数：越小越平滑（滞后越大），范围 0~1。
 * CAN 反馈 1kHz：ALPHA=0.15 → 时间常数约 6.7ms，
 * 既压住低速齿槽/换相噪声，又比 PID 周期(20ms)快得多，不拖慢闭环。
 * 仅用于 C620（仍走直报速度）。C610/GM6020 已改用角度差分测速。 */
#define SPEED_LPF_ALPHA 0.15f

/* ---------------- 多圈累计角度（角度制，度） ----------------
 * 电调直报速度在低速时噪声极大，不适合低速闭环。统一改用机械角 0~8191
 * 差分：20ms 窗口 120 RPM → 约 328 counts，量化误差仅 ±0.37 RPM。
 * 累计时处理 0~360° 回卷，得到连续多圈角度（可超 360°），
 * 同时供 Mo_Contral_DJI 差分测速和位置/增量角度环使用。 */
#define DJI_ANGLE_SCALE (360.0f / 8192.0f)   /* counts → 度 */

typedef struct {
    float total_deg;
    float encoder_deg;
    uint8_t valid;
} DJI_Angle_t;

/* 按型号、CAN、ID 隔离；首帧仍作为上电相对零点。 */
static DJI_Angle_t angles[C620 + 1][3][8];

static void DJI_Angle_Accumulate(uint8_t type, uint8_t c, uint8_t id, uint16_t counts) {
    DJI_Angle_t *a = &angles[type][c][id];
    float deg = (float)counts * DJI_ANGLE_SCALE;
    if (a->valid) {
        float d = deg - a->encoder_deg;
        if (d >  180.0f) d -= 360.0f;
        if (d < -180.0f) d += 360.0f;
        a->total_deg += d;
    }
    a->encoder_deg = deg;
    a->valid = 1U;
}

uint8_t DJI_ReadAngles(uint8_t type, uint8_t can_ch, uint8_t id,
                       float *encoder_deg, float *total_deg)
{
    if (!Mo_DJI_IsConfigured(type, id, can_ch)) return 0U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    DJI_Angle_t a = angles[type][can_ch - 1][id - 1];
    if (!primask) __enable_irq();
    if (!a.valid) return 0U;
    if (encoder_deg) *encoder_deg = a.encoder_deg;
    if (total_deg) *total_deg = a.total_deg;
    return 1U;
}

float DJI_Angle_ByType_Deg(uint8_t type, uint8_t can_ch, uint8_t id) {
    float total = 0.0f;
    DJI_ReadAngles(type, can_ch, id, NULL, &total);
    return total;
}
float DJI_Angle_MultiTurn_Deg(uint8_t can_ch, uint8_t id) {
    /* 兼容旧接口：同号时优先 C610/C620，未登记时回退到 GM6020。 */
    uint8_t type = Mo_Get_C610C620_Type(can_ch, id);
    return DJI_Angle_ByType_Deg(type == 0U ? GM6020 : type, can_ch, id);
}
/* bsp_fdcan.c 里的接收缓冲与 ID（全局，此处 extern 引用，不拷贝） */
extern uint8_t  rx_data1[64];
extern uint16_t rec_id1;
extern uint8_t  rx_data2[64];
extern uint16_t rec_id2;
extern uint8_t  rx_data3[64];
extern uint16_t rec_id3;

/* Mo_Contral_DJI.c 里的反馈状态数组 */
extern Mo_PID_Data GM6020_stat[3][8];
extern Mo_PID_Data C610_stat[3][8];
extern Mo_PID_Data C620_stat[3][8];

/* Mo_Contral_DJI.c 里按 CAN 通道 + 电机 ID 记录的 C610/C620 类型 */
extern uint8_t DJI_C610C620_Type[3][8];

/**
 * @brief  大疆电机反馈解析：把三种电机的转速/角度写入对应的 *_stat 结构体
 * @param  Can_Ch  CAN 口：1 / 2 / 3
 * @note   反馈帧（8 字节，大端，高位在前）：
 *           DATA[0..1] 机械角 0~8191
 *           DATA[2..3] 转速 rpm（int16 带符号）
 *         反馈 ID：
 *           GM6020     = 0x204 + ID（1~7）→ 0x205~0x20B
 *           C610 / C620 = 0x200 + ID（1~8）→ 0x201~0x208
 *         C610 与 C620 共享反馈 ID；由 DJI_C610C620_Type[Can_Ch-1][ID-1]
 *         决定该 ID 是 C610 还是 C620（同一路可以混装）。
 */
void Can_Data_Processing_DJI(uint8_t Can_Ch) {
    if (!DJI_Can_IsEnabled(Can_Ch)) return;   /* 该通道未使能，直接跳过解析 */

    uint8_t  *rx_data;
    uint16_t  rec_id;

    switch (Can_Ch) {
        case 1: rx_data = rx_data1; rec_id = rec_id1; break;
        case 2: rx_data = rx_data2; rec_id = rec_id2; break;
        case 3: rx_data = rx_data3; rec_id = rec_id3; break;
        default: return;
    }

    /* 大端解析：机械角 0~8191，转速 rpm */
    uint16_t angle = (uint16_t)((rx_data[0] << 8) | rx_data[1]);
    if (angle >= 8192U) return;
    int16_t  speed = (int16_t)((rx_data[2] << 8) | rx_data[3]);

    uint8_t c  = Can_Ch - 1;
    uint8_t id;

    /* C610 / C620：反馈 ID = 0x200 + ID（1~8），按 ID 查类型决定反馈处理 */
    if (rec_id > C610_CALLBACK && rec_id <= C610_CALLBACK + 8) {
        id = (uint8_t)(rec_id - C610_CALLBACK);   /* 1~8 */
        uint8_t ctype = DJI_C610C620_Type[c][id - 1U];
        if (ctype == C610) {
            /* C610：累积多圈角度（测速在 Mo_Contral_DJI 用多圈角度差分做） */
            DJI_Angle_Accumulate(ctype, c, id - 1, angle);
            return;
        }
        if (ctype == C620) {
            /* C620 用回报转速直接做速度环反馈；同时累积多圈角度，供位置/增量环使用 */
            DJI_Angle_Accumulate(ctype, c, id - 1, angle);
            C620_stat[c][id - 1].Speed.Actual += SPEED_LPF_ALPHA * (speed - C620_stat[c][id - 1].Speed.Actual);
            return;
        }
    }

    /* GM6020：反馈 ID = 0x204 + ID（1~7），同样用多圈角度差分（补上 C610 已有的测速能力） */
    if (rec_id > GM6020_CALLBACK && rec_id <= GM6020_CALLBACK + 7) {
        id = (uint8_t)(rec_id - GM6020_CALLBACK);  /* 1~7 */
        if (Mo_DJI_IsConfigured(GM6020, id, Can_Ch)) {
            DJI_Angle_Accumulate(GM6020, c, id - 1, angle);
        }
    }
}

/* ==================== 达妙电机反馈解析 ====================
 * 反馈帧（ID = MasterID）：
 *   D0      : ID | ERR<<4
 *   D1,D2   : pos 16bit（高位在前），映射到 ±p_max
 *   D3,D4   : vel 12bit，D4 高 4 位为 vel 低 4 位、低 4 位为 tor 高 4 位
 *   D5      : tor 低 8 位
 *   D6,D7   : MOS 温度 / 绕组温度（此处不使用）
 * 位置在 ±p_max 回卷，按半量程 p_max 判定后累加成多圈连续角度。 */
#define DM_RADS2RPM 9.549296586f   /* 60 / (2π) */

static float DM_U2F(uint16_t x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    return ((float)x / (float)((1u << bits) - 1u)) * span + x_min;
}

void Can_Data_Processing_DM(uint8_t Can_Ch) {
    if (!DM_Can_IsEnabled(Can_Ch)) return;    /* 该通道未使能，直接跳过解析 */

    uint8_t  *rx_data;
    uint16_t  rec_id;

    switch (Can_Ch) {
        case 1: rx_data = rx_data1; rec_id = rec_id1; break;
        case 2: rx_data = rx_data2; rec_id = rec_id2; break;
        case 3: rx_data = rx_data3; rec_id = rec_id3; break;
        default: return;
    }

    uint8_t c = Can_Ch - 1;

    for (uint8_t i = 0; i < 8; i++) {
        DM_Mo_Data *m = &Mo_Setting[c][i];
        if (m->proto == NULL || m->master_id != rec_id) continue;
        if (m->p_max <= 0.0f || m->v_max <= 0.0f || m->t_max <= 0.0f) return;  /* 量程未标定 */

        uint16_t p_int = (uint16_t)((rx_data[1] << 8) | rx_data[2]);
        uint16_t v_int = (uint16_t)((rx_data[3] << 4) | (rx_data[4] >> 4));
        uint16_t t_int = (uint16_t)(((rx_data[4] & 0x0F) << 8) | rx_data[5]);

        float pos = DM_U2F(p_int, -m->p_max, m->p_max, 16);
        float vel = DM_U2F(v_int, -m->v_max, m->v_max, 12);
        float tor = DM_U2F(t_int, -m->t_max, m->t_max, 12);

        /* 多圈累计：首帧直接给初值，之后按回卷修正累加 */
        if (!m->fb_valid) {
            m->pos_last_rad      = pos;
            m->pos_multiturn_rad = pos;
            m->fb_valid          = 1;
        } else {
            float d = pos - m->pos_last_rad;
            if (d >  m->p_max) d -= 2.0f * m->p_max;
            if (d < -m->p_max) d += 2.0f * m->p_max;
            m->pos_multiturn_rad += d;
            m->pos_last_rad = pos;
        }

        m->pos_rad  = pos;
        m->vel_rads = vel;
        m->tor_nm   = tor;
        m->err      = (uint8_t)((rx_data[0] >> m->proto->fb_err_shift) & 0x0F);

        /* 只有 ERR=1 才算“已使能”的确认反馈；记录时刻用于 MotorCtrl 的链路监视。
         * MotorCtrl 在连续两帧 ERR=1 后解除实际掉线状态。 */
        if (m->err == 1U) {
            m->last_en_fb_tick = HAL_GetTick();
            m->link_retry_sent = 0U;
            if (m->err1_streak < DM_RECOVERY_ERR1_FRAMES) {
                m->err1_streak++;
            }
        } else {
            m->err1_streak = 0U;
        }

        /* 速度环反馈：输出轴 rad/s → RPM */
        m->PID_Data.Speed.Actual = vel * DM_RADS2RPM;
        return;
    }
}
