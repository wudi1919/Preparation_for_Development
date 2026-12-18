//
// CRSF 遥控器接收解析 + 遥控器状态机
//
// 数据来源：ELRS 接收机的 CRSF 串口输出（本项目接在 USART10 上）。
// 接收机主动输出两类帧：
//   0x16 RC 通道帧：每收到一个空口包一帧，26 字节，16 通道 x 11bit
//   0x14 链路统计帧：约 10Hz，14 字节
//
// 链路状态机：
//   DISCONNECTED --(收到合法的 0x16 通道帧)--> CONNECTED
//   CONNECTED    --(超过 RC_LINK_TIMEOUT_MS 没再收到 0x16)--> DISCONNECTED
//

#ifndef H7_PREPARED_DEVELOPMENT_REMOTE_CONTROL_H
#define H7_PREPARED_DEVELOPMENT_REMOTE_CONTROL_H

#include <stdint.h>
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 遥控器通道数：数组大小、0x16 帧解包、帧长校验、CRC 覆盖长度都按这个宏推导。
 * CRSF 0x16 (RC_CHANNELS_PACKED) 每通道 11bit，标准 ELRS 最多 16 个通道。 */
#define RC_CHANNEL_COUNT     16U
#define RC_LINK_TIMEOUT_MS   500U

/* CRSF 通道 11bit 值到脉宽的对应关系（常用端点/中位） */
#define RC_CH_MIN            172U   /* 988us  */
#define RC_CH_MID            992U   /* 1500us */
#define RC_CH_MAX            1811U  /* 2012us */

typedef enum {
    RC_STATE_DISCONNECTED = 0,  /* 上电未收到有效帧，或链路超时 */
    RC_STATE_CONNECTED    = 1   /* 正在持续收到有效的 0x16 通道帧 */
} RC_LinkState_e;

typedef struct {
    RC_LinkState_e state;                          /* 链路状态机当前状态 */
    uint16_t channels[RC_CHANNEL_COUNT];           /* 通道原始 11bit 值 */
    float    channel_norm[RC_CHANNEL_COUNT];       /* 归一化到 -1.0 ~ +1.0 */

    uint32_t last_frame_ms;                        /* 最近一次收到 0x16 的时刻(ms) */
    uint32_t frame_count;                          /* 收到的合法 0x16 帧数 */
    uint32_t crc_error_count;                      /* CRC 错误的帧数 */
    uint32_t link_stats_count;                     /* 收到的合法 0x14 帧数 */

    /* 来自 0x14 链路统计帧 */
    uint8_t  lq;                                   /* 上行链路质量 0~100 */
    int8_t   snr;                                  /* 上行 SNR，单位 dB */
    uint8_t  rssi1;                                /* 天线1 RSSI，正数表示 -dBm */
    uint8_t  rssi2;                                /* 天线2 RSSI */
    uint8_t  active_antenna;                       /* 当前使用的天线 0/1 */
    uint8_t  rf_mode;                              /* 空口速率枚举（ELRS 自定义） */
    uint8_t  uplink_tx_power;                      /* 发射功率枚举 */
} RemoteControl_t;

/* 全局遥控器状态（由 RC 任务解析后修改） */
extern RemoteControl_t g_rc;

/* ===== 临时串口测试用：UART10 接收统计，验证完删除 ===== */
extern volatile uint32_t rc_uart_rx_bytes;
extern volatile uint32_t rc_uart_rx_errors;
extern volatile uint32_t rc_uart_start_status;
extern volatile uint32_t rc_uart_rearm_failures;
extern volatile uint8_t  rc_uart_last_bytes[16];
extern volatile uint8_t  rc_uart_last_len;

/* 清零状态机和解析器；通道默认填中位 */
void RemoteControl_Init(void);

/* 喂入任意长度的 CRSF 字节流（内部是逐字节状态机） */
void RemoteControl_FeedBytes(const uint8_t *data, uint16_t size);

/* RC 任务入口辅助：阻塞等待串口字节流并解析，timeout_ms 超时后返回。 */
void RemoteControl_ReceiveAndParse(uint32_t timeout_ms);

/* 在 RC 任务里周期调用，做链路超时状态切换 */
void RemoteControl_Task(uint32_t now_ms);

/* 按通道号 1~16 读取通道值/归一化值 */
uint16_t RemoteControl_GetChannel(uint8_t channel);
float    RemoteControl_GetChannelNorm(uint8_t channel);

uint8_t  RemoteControl_IsConnected(void);

/* 由 Serial.c 的 HAL 串口回调转发进来（函数内部只处理 USART10） */
void RemoteControl_UartRxEvent(UART_HandleTypeDef *huart, uint16_t size);
void RemoteControl_UartError(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* H7_PREPARED_DEVELOPMENT_REMOTE_CONTROL_H */
