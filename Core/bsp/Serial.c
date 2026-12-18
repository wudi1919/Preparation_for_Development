//
// Created by Ken on 2026/10/19.
//

#include "Serial.h"
#include "usart.h"
#include <stdio.h>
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

static volatile uint8_t s_rx_pending = 0U;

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
    s_rx_pending = 0U;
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
    HAL_UARTEx_ReceiveToIdle_DMA(&SERIAL_UART, rx_buffer, RX_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(SERIAL_UART.hdmarx, DMA_IT_HT);

    /* 遥控器（USART10 / PE2）：接收和解析都封装在 remote_control 模块里 */
    RemoteControl_Init();
}

/* 运行时 ORE/FE/NE 兜底：清错误标志并置 pending，让 Console 任务走 Serial_RxPoll() 重开接收 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == SERIAL_UART_INST) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        s_rx_pending = 1U;
    }
    else if (huart->Instance == USART10) {
        RemoteControl_UartError(huart);
    }
}

void UART_Print_singal(uint8_t Byte) {
    HAL_UART_Transmit(&SERIAL_UART, (uint8_t *)&Byte, 1, HAL_MAX_DELAY);
}

int fputc(int ch, FILE *f)
{
    UART_Print_singal(ch);//将printf的底层重定向到自己的发送字节函数
    return ch;
}

void Print_Array(uint8_t* Array, uint8_t length) {
    for (uint8_t i = 0; i < length; i++) {
        UART_Print_singal(Array[i]);
    }
}//这里数组首地址也可以是字符串首地址

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == SERIAL_UART_INST)
    {
        dbg_rx_evt++;
        if (Size > 0U) {
            BaseType_t woken = pdFALSE;
            (void)xStreamBufferSendFromISR(s_rx_stream, rx_buffer, Size, &woken);
            s_rx_pending = 1U;
            portYIELD_FROM_ISR(woken);
        }
        __HAL_UART_CLEAR_OREFLAG(huart);
        /* 不在这里重开 DMA：等 Console 任务把字节读完、解析完再重开，
         * 避免 DMA 缓冲被下一帧覆盖。 */
    }
    else if (huart->Instance == USART10) {
        RemoteControl_UartRxEvent(huart, Size);
    }
}

// void Serial_SendString(char *String)
void Serial_SendString(const char *String)
{
    int i;
    for (i = 0; String[i] != '\0'; i ++)//遍历字符数组（字符串），遇到字符串结束标志位后停止
    {
        UART_Print_singal(String[i]);		//依次调用Serial_SendByte发送每个字节数据
    }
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
    if (s_rx_pending == 0U) {
        return;
    }
    s_rx_pending = 0U;

    uint8_t buf[32];
    for (;;) {
        size_t n = xStreamBufferReceive(s_rx_stream, buf, sizeof(buf), 0);
        if (n == 0U) {
            break;
        }
        for (size_t i = 0; i < n; i++) {
            Serial_ParsePidByte(buf[i]);
        }
    }

    /* 重开前清错误标志并 AbortReceive：ORE 等错误后 HAL 内部状态可能还停在
     * BUSY，直接 ReceiveToIdle_DMA 会静默失败（实测抓到）。 */
    __HAL_UART_CLEAR_OREFLAG(&SERIAL_UART);
    HAL_UART_AbortReceive(&SERIAL_UART);
    HAL_UARTEx_ReceiveToIdle_DMA(&SERIAL_UART, rx_buffer, RX_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(SERIAL_UART.hdmarx, DMA_IT_HT);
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
