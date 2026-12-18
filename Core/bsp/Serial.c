//
// Created by Ken on 2026/10/19.
//

#include "Serial.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "PID_Calculator.h"
#include "Mo_Contral_DJI.h"
#include "Remote_Control.h"
#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "task.h"
#include "rtos_tasks.h"
#include "main.h"

/* rx_buffer 必须放在 DMA 可访问的 RAM_D2（见 .ld 的 .dma_buffer 段）：
 * 默认 .bss 在 DTCMRAM，而 DMA1/DMA2 物理上访问不到 DTCM，
 * 会导致 DMA 首字节传输即锁死、UART 接收永久死亡（实测抓到）。
 * aligned(32) 是为了 D-Cache 维护按缓存行对齐。 */
__attribute__((section(".dma_buffer"), aligned(32)))
static uint8_t rx_buffer[RX_BUFFER_SIZE] = {0};

volatile uint32_t dbg_rx_evt = 0;   /* RX 空闲事件计数：调试串口接收是否工作 */

/* UART7 接收字节先由中断写入 stream buffer，Console 任务再解析。
 * stream buffer 使用静态存储，避免在调度器启动前依赖动态分配。 */
#define UART7_RX_STREAM_SIZE  512U

static StreamBufferHandle_t s_rx_stream = NULL;
static StaticStreamBuffer_t s_rx_stream_ctrl;
static uint8_t s_rx_stream_storage[UART7_RX_STREAM_SIZE] __attribute__((aligned(4)));

static volatile uint8_t rx_retry;
volatile uint32_t uart7_rx_dropped, uart7_tx_dropped, uart7_tx_completed;

/* 任务写入，UART7 完成中断释放。正在发送的段也占用队列空间。 */
#define TX_CAP 1024U
static uint8_t tx_buf[TX_CAP];
static volatile uint16_t head, tail, active;
static volatile uint32_t tx_started;

static void TxKick(void)
{
    if (active || tail == head) return;
    active = (head > tail) ? head - tail : TX_CAP - tail;
    tx_started = HAL_GetTick();
    if (HAL_UART_Transmit_IT(&SERIAL_UART, &tx_buf[tail], active) != HAL_OK)
        active = 0;
}

static void TxQueue(const uint8_t *data, size_t len)
{
    if (!len || !data) return;
    taskENTER_CRITICAL();
    size_t free_bytes = (tail + TX_CAP - head - 1U) % TX_CAP;
    if (len > free_bytes) {
        ++uart7_tx_dropped;
    } else {
        size_t first = TX_CAP - head;
        if (first > len) first = len;
        memcpy(tx_buf + head, data, first);
        if (first < len) memcpy(tx_buf, data + first, len - first);
        head = (head + len) % TX_CAP;
        TxKick();
    }
    taskEXIT_CRITICAL();
}

static void TxRelease(void)
{
    tail = (tail + active) % TX_CAP;
    active = 0;
    TxKick();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h)
{
    if (h == &SERIAL_UART) {
        ++uart7_tx_completed;
        TxRelease();
    }
}

void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *h)
{
    if (h == &SERIAL_UART) {
        ++uart7_tx_dropped;
        TxRelease();
    }
}

static void RxStart(void)
{
    __HAL_UART_CLEAR_OREFLAG(&SERIAL_UART);
    rx_retry = HAL_UARTEx_ReceiveToIdle_DMA(&SERIAL_UART, rx_buffer, RX_BUFFER_SIZE) != HAL_OK;
    __HAL_DMA_DISABLE_IT(SERIAL_UART.hdmarx, DMA_IT_HT);
}

/* 调参帧解析状态机：0x55 0xAA + 3×int16（大端） */
static uint8_t s_pid_state = 0U;
static uint8_t s_pid_buf[6];
static uint8_t s_pid_len = 0U;

static void Serial_ParsePidByte(uint8_t byte);

void Serial_Init(void)
{
    s_rx_stream = xStreamBufferCreateStatic(sizeof(s_rx_stream_storage),
                                            1U,
                                            s_rx_stream_storage,
                                            &s_rx_stream_ctrl);
    if (s_rx_stream == NULL) {
        Error_Handler();
    }
    rx_retry = 0;
    s_pid_state = 0U;
    s_pid_len = 0U;
    dbg_rx_evt = 0U;

    /* PE7(UART7_RX) 在 CubeMX 里是 NOPULL：线不驱动时引脚浮空会随机进毛刺字节，
     * 触发 ORE → HAL 中止 DMA 并解除接收武装 → 串口接收永久死亡（实测抓到）。
     * 这里改为上拉，浮空时读回空闲高电平，从源头灭掉毛刺。 */
    GPIO_InitTypeDef rx_pull = {0};
    rx_pull.Pin       = GPIO_PIN_7;
    rx_pull.Mode      = GPIO_MODE_AF_PP;
    rx_pull.Alternate = GPIO_AF7_UART7;
    rx_pull.Pull      = GPIO_PULLUP;
    rx_pull.Speed     = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &rx_pull);

    /* 清可能已锁存的错误/空闲标志，再武装接收 */
    __HAL_UART_CLEAR_OREFLAG(&SERIAL_UART);
    __HAL_UART_CLEAR_FEFLAG(&SERIAL_UART);
    __HAL_UART_CLEAR_NEFLAG(&SERIAL_UART);
    __HAL_UART_CLEAR_IDLEFLAG(&SERIAL_UART);
    RxStart();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart == &SERIAL_UART) {
        rx_retry = 1U;
    }
    else if (huart->Instance == USART10) {
        RemoteControl_UartError(huart);
    }
}

void UART_Print_singal(uint8_t Byte) {
    TxQueue(&Byte, 1);
}

int fputc(int ch, FILE *f)
{
    UART_Print_singal(ch);//将printf的底层重定向到自己的发送字节函数
    return ch;
}

void Print_Array(uint8_t* Array, uint8_t length) {
    TxQueue(Array, length);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &SERIAL_UART) {
        if (huart->RxEventType == HAL_UART_RXEVENT_HT) return;
        ++dbg_rx_evt;
        BaseType_t woken = pdFALSE;
        if (Size && Size <= RX_BUFFER_SIZE)
            uart7_rx_dropped += Size - xStreamBufferSendFromISR(s_rx_stream, rx_buffer, Size, &woken);
        RxStart();
        portYIELD_FROM_ISR(woken);
    } else if (huart->Instance == USART10) {
        RemoteControl_UartRxEvent(huart, Size);
    }
}

void Serial_SendString(const char *String)
{
    if (String) TxQueue((const uint8_t *)String, strlen(String));
}
// void Serial_Printf(char *format, ...)//这个是printf的重定义
void Serial_Printf(const char *format, ...)//这个是printf的重定义
{
    char String[256];				//定义字符数组
    va_list arg;					//定义可变参数列表数据类型的变量arg
    va_start(arg, format);			//从format开始，接收参数列表到arg变量
    vsnprintf(String, sizeof(String), format, arg);	//使用vsnprintf限制长度，防止栈溢出
    va_end(arg);					//结束变量arg
    Serial_SendString(String);		//串口发送字符数组（字符串）
}

static void Serial_ParsePidByte(uint8_t byte)
{
    if (s_pid_state == 0U) {
        if (byte == 0x55U) s_pid_state = 1U;
        return;
    }
    if (s_pid_state == 1U) {
        if (byte == 0xAAU) {
            s_pid_state = 2U;
            s_pid_len = 0U;
        } else if (byte != 0x55U) {
            s_pid_state = 0U;
        }
        return;
    }

    s_pid_buf[s_pid_len++] = byte;
    if (s_pid_len < sizeof(s_pid_buf)) {
        return;
    }

    int16_t kp100 = (int16_t)((s_pid_buf[0] << 8) | s_pid_buf[1]);
    int16_t ki100 = (int16_t)((s_pid_buf[2] << 8) | s_pid_buf[3]);
    int16_t kd100 = (int16_t)((s_pid_buf[4] << 8) | s_pid_buf[5]);
    float kp = kp100 / 100.0f;
    float ki = ki100 / 100.0f;
    float kd = kd100 / 100.0f;

    /* 增益合法性检查：防止噪声恰好拼出帧头后写入离谱参数 */
    if (kp >= 0.0f && kp <= 50.0f && ki >= 0.0f && ki <= 50.0f && kd >= 0.0f && kd <= 50.0f) {
        /* 调参目标固定为 CAN1 / ID5，但类型从配置表查，混装 C610/C620 时不会改错 stat */
        uint8_t pid_type = Mo_Get_C610C620_Type(1U, 5U);
        if (pid_type == C610 || pid_type == C620) {
            if (MotorCtrl_RequestPidConfig(pid_type, 5U, 1U, kp, ki, kd, 1000.0f, 3000.0f) == 0) {
                Serial_Printf("OK Kp=%.2f Ki=%.2f Kd=%.2f\r\n", kp, ki, kd);
            } else {
                Serial_Printf("ERR motor busy\r\n");
            }
        } else {
            Serial_Printf("ERR no C610/C620 motor at CAN1/ID5\r\n");
        }
    }

    s_pid_state = 0U;
    s_pid_len = 0U;
}

void Serial_RxPoll(void)
{
    taskENTER_CRITICAL();
    if (rx_retry && SERIAL_UART.RxState == HAL_UART_STATE_READY) RxStart();
    /* 115200 baud 下整个队列传输约 89ms。中断丢失时异步撤销超时段。 */
    if (active && HAL_GetTick() - tx_started > 200U) {
        HAL_UART_AbortTransmit_IT(&SERIAL_UART);
    } else TxKick();
    taskEXIT_CRITICAL();

    uint8_t buf[64];
    for (unsigned batch = 0; batch < 4; ++batch) {
        size_t n = xStreamBufferReceive(s_rx_stream, buf, sizeof(buf), 0);
        if (!n) break;
        for (size_t i = 0; i < n; i++) Serial_ParsePidByte(buf[i]);
    }
}
void PID_PFINT(PID_Data * p) {
    Serial_Printf("%f,%f,%f,%f\n", p->Target,p->Actual,p->Error0,p->Out);
}

/* 打印欧拉角（角度制），用指针传参避免拷贝 */
#define RAD_TO_DEG 57.2957795f   // 弧度转角度：180/π

void Serial_Print_Euler(const EulerAngle_t *angle) {
    if (angle == NULL) return;
    Serial_Printf("%f,%f,%f\n",
                  angle->yaw   * RAD_TO_DEG,
                  angle->pitch * RAD_TO_DEG,
                  angle->roll  * RAD_TO_DEG);
}
