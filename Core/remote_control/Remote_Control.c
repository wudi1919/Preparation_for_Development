//
// CRSF 遥控器接收解析 + 遥控器状态机
//

#include "Remote_Control.h"
#include "stm32h7xx_hal.h"
#include "usart.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stream_buffer.h"
#include <string.h>

#define CRSF_SYNC_BYTE             0xC8U

#define CRSF_TYPE_RC_CHANNELS      0x16U   /* RC_CHANNELS_PACKED */
#define CRSF_TYPE_LINK_STATS       0x14U   /* LINK_STATISTICS */

#define CRSF_MAX_FRAME_LEN         64U     /* [地址][长度][类型][负载][CRC]，最大 64 字节 */
#define CRSF_RC_CHANNEL_BITS       11U     /* 0x16 帧每个通道 11bit */
#define CRSF_RC_PAYLOAD_BYTES      ((RC_CHANNEL_COUNT * CRSF_RC_CHANNEL_BITS + 7U) / 8U)
/* 长度字段 = 类型(1) + 通道负载 + CRC(1)；16 通道时为 24 (0x18) */
#define CRSF_RC_FRAME_LEN          (CRSF_RC_PAYLOAD_BYTES + 2U)
#define CRSF_LINK_STATS_FRAME_LEN  0x0CU   /* 长度字段 12 = 类型1 + 10 + CRC1 */

RemoteControl_t g_rc;

/* ===== 临时串口测试用：UART10 接收统计，验证完删除 ===== */
volatile uint32_t rc_uart_rx_bytes = 0;
volatile uint32_t rc_uart_rx_errors = 0;
volatile uint32_t rc_uart_start_status = 0;
volatile uint32_t rc_uart_rearm_failures = 0;
volatile uint8_t  rc_uart_last_bytes[16] = {0};
volatile uint8_t  rc_uart_last_len = 0;

/* UART10 DMA 接收缓冲（必须放在 DMA 可访问的 RAM_D2） */
#define RC_UART_RX_BUFFER_SIZE 64U
__attribute__((section(".dma_buffer"), aligned(32)))
static uint8_t rc_uart_rx_buffer[RC_UART_RX_BUFFER_SIZE] = {0};

/* 中断只把字节放进 stream buffer；CRSF 解析在 RC 任务里做。 */
#define RC_RX_STREAM_SIZE 512U
static StreamBufferHandle_t s_rc_rx_stream = NULL;
static StaticStreamBuffer_t s_rc_rx_stream_ctrl;
static uint8_t s_rc_rx_stream_storage[RC_RX_STREAM_SIZE] __attribute__((aligned(4)));

/* ---------------- CRSF 字节流解析状态机 ---------------- */

typedef struct {
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t pos;           /* 已缓存的字节数 */
} CRSF_Parser_t;

static CRSF_Parser_t s_parser;

/* CRC8 DVB-S2：多项式 0xD5，初值 0。
 * CRSF 只对 Type + Payload 计算，不包括地址和长度。 */
static uint8_t crsf_crc8(const uint8_t *data, uint16_t size)
{
    uint8_t crc = 0;

    for (uint16_t i = 0; i < size; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x80U) {
                crc = (uint8_t)((crc << 1) ^ 0xD5U);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }

    return crc;
}

/* 11bit 原始值 -> -1.0 ~ +1.0；超出 172/1811 的扩展行程会被限幅 */
static float remote_channel_to_norm(uint16_t value)
{
    float norm;

    if (value >= RC_CH_MID) {
        norm = (float)(value - RC_CH_MID) / (float)(RC_CH_MAX - RC_CH_MID);
    } else {
        norm = -(float)(RC_CH_MID - value) / (float)(RC_CH_MID - RC_CH_MIN);
    }

    if (norm > 1.0f) {
        norm = 1.0f;
    } else if (norm < -1.0f) {
        norm = -1.0f;
    }

    return norm;
}

/* 解析 0x16 帧：RC_CHANNEL_COUNT 个通道 x 11bit，LSB-first */
static void remote_update_rc_channels(const uint8_t *frame)
{
    uint16_t channels[RC_CHANNEL_COUNT];
    uint32_t bits = 0;
    uint32_t available = 0;
    uint8_t index = 3;  /* frame[0]=地址, frame[1]=长度, frame[2]=类型 */

    for (uint8_t ch = 0; ch < RC_CHANNEL_COUNT; ch++) {
        while (available < CRSF_RC_CHANNEL_BITS) {
            bits |= ((uint32_t)frame[index++]) << available;
            available += 8U;
        }
        channels[ch] = (uint16_t)(bits & 0x7FFU);
        bits >>= CRSF_RC_CHANNEL_BITS;
        available -= CRSF_RC_CHANNEL_BITS;
    }

    for (uint8_t ch = 0; ch < RC_CHANNEL_COUNT; ch++) {
        g_rc.channels[ch] = channels[ch];
        g_rc.channel_norm[ch] = remote_channel_to_norm(channels[ch]);
    }

    g_rc.last_frame_ms = HAL_GetTick();
    g_rc.frame_count++;

    /* 收到合法通道帧：状态机直接切到 CONNECTED */
    g_rc.state = RC_STATE_CONNECTED;
}

/* 解析 0x14 帧：10 字节链路统计 */
static void remote_update_link_stats(const uint8_t *frame)
{
    const uint8_t *payload = &frame[3];

    g_rc.rssi1            = payload[0];
    g_rc.rssi2            = payload[1];
    g_rc.lq               = payload[2];
    g_rc.snr              = (int8_t)payload[3];
    g_rc.active_antenna   = payload[4];
    g_rc.rf_mode          = payload[5];
    g_rc.uplink_tx_power  = payload[6];
    /* payload[7..9] 是回传链路 downlink RSSI / LQ / SNR，这里先不保存 */

    g_rc.link_stats_count++;
}

/* 一帧 CRC 校验通过后按类型分发 */
static void remote_handle_frame(const uint8_t *frame, uint8_t frame_len)
{
    uint8_t type = frame[2];

    if (type == CRSF_TYPE_RC_CHANNELS && frame_len == CRSF_RC_FRAME_LEN) {
        remote_update_rc_channels(frame);
    } else if (type == CRSF_TYPE_LINK_STATS && frame_len == CRSF_LINK_STATS_FRAME_LEN) {
        remote_update_link_stats(frame);
    }
}

void RemoteControl_Init(void)
{
    s_rc_rx_stream = xStreamBufferCreateStatic(sizeof(s_rc_rx_stream_storage),
                                               1U,
                                               s_rc_rx_stream_storage,
                                               &s_rc_rx_stream_ctrl);
    if (s_rc_rx_stream == NULL) {
        Error_Handler();
    }

    memset(&g_rc, 0, sizeof(g_rc));
    memset(&s_parser, 0, sizeof(s_parser));

    for (uint8_t ch = 0; ch < RC_CHANNEL_COUNT; ch++) {
        g_rc.channels[ch] = RC_CH_MID;
        g_rc.channel_norm[ch] = 0.0f;
    }

    g_rc.state = RC_STATE_DISCONNECTED;

    /* 临时调试量清零 */
    rc_uart_rx_bytes = 0;
    rc_uart_rx_errors = 0;
    rc_uart_start_status = 0;
    rc_uart_rearm_failures = 0;
    rc_uart_last_len = 0;
    memset((void *)rc_uart_last_bytes, 0, sizeof(rc_uart_last_bytes));

    /* UART10（接收机 CRSF）：参考 RC_R1 工程，用 DMA + IDLE 接收。
     * 这里只负责启动和 NVIC；真正解析在 Serial.c 转发进来的回调里。 */
    __HAL_UART_CLEAR_OREFLAG(&huart10);
    __HAL_UART_CLEAR_FEFLAG(&huart10);
    __HAL_UART_CLEAR_NEFLAG(&huart10);
    __HAL_UART_CLEAR_PEFLAG(&huart10);
    __HAL_UART_CLEAR_IDLEFLAG(&huart10);

    /* 该中断后续要调用 FreeRTOS 的 FromISR API，优先级必须不高于
     * configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY（当前为 5）。 */
    HAL_NVIC_SetPriority(USART10_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(USART10_IRQn);

    rc_uart_start_status = (uint32_t)HAL_UARTEx_ReceiveToIdle_DMA(&huart10, rc_uart_rx_buffer, RC_UART_RX_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(huart10.hdmarx, DMA_IT_HT);
}

/* 中断入口（USART10 global interrupt 在 CubeMX 里没打开，这里补上） */
void USART10_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart10);
}

/* 由 Serial.c 的 HAL_UARTEx_RxEventCallback 调用：解析这一批字节并重启 DMA */
void RemoteControl_UartRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart->Instance != USART10) {
        return;
    }

    /* 半传输中断已关闭；万一进来就直接返回，接收还在继续，等 IDLE/TC 回调 */
    if (huart->RxEventType == HAL_UART_RXEVENT_HT) {
        return;
    }

    BaseType_t woken = pdFALSE;
    if (size > 0U) {
        rc_uart_rx_bytes += size;

        /* 临时调试：记录前 16 个原始字节 */
        uint16_t room = (rc_uart_last_len < 16U) ? (uint16_t)(16U - rc_uart_last_len) : 0U;
        uint16_t copy = (size < room) ? size : room;
        for (uint16_t i = 0; i < copy; i++) {
            rc_uart_last_bytes[rc_uart_last_len + i] = rc_uart_rx_buffer[i];
        }
        rc_uart_last_len = (uint8_t)(rc_uart_last_len + copy);

        /* 不在这里解析：交给 RC 任务 */
        (void)xStreamBufferSendFromISR(s_rc_rx_stream, rc_uart_rx_buffer, size, &woken);
    }

    __HAL_UART_CLEAR_OREFLAG(huart);
    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, rc_uart_rx_buffer, RC_UART_RX_BUFFER_SIZE) != HAL_OK) {
        rc_uart_rearm_failures++;
    }
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
    portYIELD_FROM_ISR(woken);
}

/* 由 Serial.c 的 HAL_UART_ErrorCallback 调用 */
void RemoteControl_UartError(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART10) {
        return;
    }

    rc_uart_rx_errors++;
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    huart->ErrorCode = HAL_UART_ERROR_NONE;

    if (HAL_UARTEx_ReceiveToIdle_DMA(huart, rc_uart_rx_buffer, RC_UART_RX_BUFFER_SIZE) != HAL_OK) {
        rc_uart_rearm_failures++;
    }
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
}

void RemoteControl_ReceiveAndParse(uint32_t timeout_ms)
{
    uint8_t buf[64];
    size_t n = xStreamBufferReceive(s_rc_rx_stream, buf, sizeof(buf), pdMS_TO_TICKS(timeout_ms));
    if (n > 0U) {
        RemoteControl_FeedBytes(buf, (uint16_t)n);
    }
}

void RemoteControl_FeedBytes(const uint8_t *data, uint16_t size)
{
    if (data == NULL) {
        return;
    }

    for (uint16_t i = 0; i < size; i++) {
        uint8_t *frame = s_parser.frame;
        s_parser.frame[s_parser.pos++] = data[i];

        /* 每次只保留未完成的候选帧，长度上限保证下次写入不越界。 */
        while (s_parser.pos > 0U) {
            if (frame[0] == CRSF_SYNC_BYTE) {
                if (s_parser.pos < 2U) {
                    break;
                }
                uint8_t len = frame[1];
                if (len >= 2U && len <= CRSF_MAX_FRAME_LEN - 2U) {
                    if (s_parser.pos < len + 2U) {
                        break;
                    }
                    if (crsf_crc8(&frame[2], len - 1U) == frame[len + 1U]) {
                        remote_handle_frame(frame, len);
                        s_parser.pos -= len + 2U;
                        if (s_parser.pos > 0U) {
                            memmove(frame, frame + len + 2U, s_parser.pos);
                        }
                        continue;
                    }
                    g_rc.crc_error_count++;
                }
            }

            /* 丢字节时下一帧的帧头可能已被读入，保留它及后续数据。 */
            uint8_t skip = 1U;
            while (skip < s_parser.pos && frame[skip] != CRSF_SYNC_BYTE) {
                skip++;
            }
            s_parser.pos -= skip;
            if (s_parser.pos > 0U) {
                memmove(frame, frame + skip, s_parser.pos);
            }
        }
    }
}

void RemoteControl_Task(uint32_t now_ms)
{
    /* 链路超时：CONNECTED -> DISCONNECTED */
    if (g_rc.state == RC_STATE_CONNECTED &&
        (uint32_t)(now_ms - g_rc.last_frame_ms) > RC_LINK_TIMEOUT_MS) {
        g_rc.state = RC_STATE_DISCONNECTED;
    }
}

uint16_t RemoteControl_GetChannel(uint8_t channel)
{
    if (channel >= 1U && channel <= RC_CHANNEL_COUNT) {
        return g_rc.channels[channel - 1U];
    }
    return 0U;
}

float RemoteControl_GetChannelNorm(uint8_t channel)
{
    if (channel >= 1U && channel <= RC_CHANNEL_COUNT) {
        return g_rc.channel_norm[channel - 1U];
    }
    return 0.0f;
}

uint8_t RemoteControl_IsConnected(void)
{
    return (g_rc.state == RC_STATE_CONNECTED) ? 1U : 0U;
}
