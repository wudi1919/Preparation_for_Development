#include "bsp_wdg.h"
#include "iwdg.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Serial.h"

#define WDG_CRITICAL (WDG_BIT(WDG_MOTOR) | WDG_BIT(WDG_IMU) | WDG_BIT(WDG_RC))
#define WDG_MAGIC 0x57444700UL
#define FEED_MS 100U
_Static_assert((WDG_MAGIC & (WDG_CRITICAL | WDG_FAULT_STACK | WDG_FAULT_HEAP)) == 0,
               "Fault bits must not overlap the watchdog signature");

static const uint32_t timeout_ms[WDG_TASK_COUNT] = {
    [WDG_MOTOR] = 100U, [WDG_IMU] = 100U,
    [WDG_RC] = 200U, [WDG_CONSOLE] = 1000U
};
static const char *const names[WDG_TASK_COUNT] = {"MotorCtrl", "IMU", "RC", "Console"};
static volatile uint32_t heartbeat[WDG_TASK_COUNT];
static uint32_t last_feed;
static volatile uint32_t record __attribute__((section(".wdg_record")));
static volatile char stack_task[configMAX_TASK_NAME_LEN] __attribute__((section(".wdg_record")));
char wdg_last_stack_task[configMAX_TASK_NAME_LEN];
volatile uint32_t wdg_timeout_mask;
volatile uint32_t wdg_latched_mask;
volatile uint32_t wdg_console_timeouts;
uint32_t wdg_last_fault;
uint32_t wdg_reset_flags;

void bsp_wdg_init(void)
{
#ifdef DEBUG
    __HAL_DBGMCU_FREEZE_IWDG1();
#endif
    wdg_reset_flags = RCC->RSR;
    if (wdg_reset_flags & RCC_RSR_IWDG1RSTF) {
        if (record == (WDG_MAGIC | WDG_FAULT_STACK)) {
            wdg_last_fault = WDG_FAULT_STACK;
            for (unsigned i = 0; i + 1U < sizeof(wdg_last_stack_task); ++i)
                wdg_last_stack_task[i] = stack_task[i];
            wdg_last_stack_task[sizeof(wdg_last_stack_task) - 1U] = 0;
        } else if (record == (WDG_MAGIC | WDG_FAULT_HEAP)) {
            wdg_last_fault = WDG_FAULT_HEAP;
        } else if ((record & ~WDG_CRITICAL) == WDG_MAGIC) {
            wdg_last_fault = record & WDG_CRITICAL;
        }
    }
    record = 0;
    __HAL_RCC_CLEAR_RESET_FLAGS();
}

/* 在错误现场只写保留区。此时 IWDG 已启动，禁止任务切换和继续喂狗。
 * 不调用串口、堆分配或调度 API，复位后再由 Console 输出。 */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    __disable_irq();
    stack_task[0] = 0;
    record = WDG_MAGIC | WDG_FAULT_STACK;
    if (name != NULL) {
        for (unsigned i = 0; i + 1U < sizeof(stack_task); ++i) {
            char ch = name[i];
            if (ch < ' ' || ch > '~') break;
            stack_task[i + 1U] = 0;
            stack_task[i] = ch;
        }
    }
    __DSB();
    for (;;) __WFI();
}

void vApplicationMallocFailedHook(void)
{
    __disable_irq();
    record = WDG_MAGIC | WDG_FAULT_HEAP;
    __DSB();
    for (;;) __WFI();
}

void bsp_wdg_feed(void)
{
    if (!wdg_latched_mask) {
        HAL_IWDG_Refresh(&hiwdg1);
        last_feed = HAL_GetTick();
    }
}

void WDG_Heartbeat(WDG_Task_t task)
{
    if ((unsigned)task < WDG_TASK_COUNT) heartbeat[task] = HAL_GetTick();
}

void WDG_Monitor_Check(void)
{
    static uint8_t started;
    if (wdg_latched_mask) return;

    /* 同一快照内读取时间，避免高优先级任务抢占后写入未来时间戳。 */
    taskENTER_CRITICAL();
    uint32_t now = HAL_GetTick();
    uint32_t mask = 0;
    for (unsigned i = 0; i < WDG_TASK_COUNT; ++i) {
        if (!started) heartbeat[i] = now;  /* 首轮起每个任务有一个完整超时窗口 */
        if (now - heartbeat[i] >= timeout_ms[i]) mask |= WDG_BIT(i);
    }
    started = 1;
    taskEXIT_CRITICAL();

    if ((mask & ~wdg_timeout_mask) & WDG_BIT(WDG_CONSOLE)) ++wdg_console_timeouts;
    wdg_timeout_mask = mask;
    if (mask & WDG_CRITICAL) {
        /* 锁存首个故障，即使任务恢复也不再刷新硬件看门狗。 */
        wdg_latched_mask = mask & WDG_CRITICAL;
        record = WDG_MAGIC | wdg_latched_mask;
        __DSB();
        return;
    }
    if (now - last_feed >= FEED_MS) bsp_wdg_feed();
}

/* 由 Console 初始化串口后调用，Monitor 不依赖串口输出。 */
void WDG_ReportReset(void)
{
    if (!(wdg_reset_flags & RCC_RSR_IWDG1RSTF)) return;
    Serial_Printf("[WDG] IWDG1 reset, fault mask=0x%lx\r\n", (unsigned long)wdg_last_fault);
    if (wdg_last_fault == WDG_FAULT_STACK) {
        Serial_Printf("[WDG] FreeRTOS stack overflow, task=%s\r\n",
                      wdg_last_stack_task[0] ? wdg_last_stack_task : "unknown");
        return;
    }
    if (wdg_last_fault == WDG_FAULT_HEAP) {
        Serial_Printf("[WDG] FreeRTOS heap allocation failed\r\n");
        return;
    }
    if (!wdg_last_fault) Serial_Printf("[WDG] No task record\r\n");
    for (unsigned i = 0; i < WDG_TASK_COUNT; ++i) {
        if (wdg_last_fault & WDG_BIT(i))
            Serial_Printf("[WDG] %s timeout %lu ms\r\n", names[i], (unsigned long)timeout_ms[i]);
    }
}