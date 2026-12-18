//
// 独立看门狗（IWDG1）的低层封装。
//

#ifndef H7_PREPARED_DEVELOPMENT_BSP_WDG_H
#define H7_PREPARED_DEVELOPMENT_BSP_WDG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef enum {
    WDG_MOTOR, WDG_IMU, WDG_RC, WDG_CONSOLE, WDG_TASK_COUNT
} WDG_Task_t;

#define WDG_BIT(task) (1UL << (task))
/* 独立于任务心跳掩码的内核故障位。 */
#define WDG_FAULT_STACK  0x10UL
#define WDG_FAULT_HEAP   0x20UL
extern char wdg_last_stack_task[];
extern volatile uint32_t wdg_timeout_mask;
extern volatile uint32_t wdg_latched_mask;
extern volatile uint32_t wdg_console_timeouts;
extern uint32_t wdg_last_fault;
extern uint32_t wdg_reset_flags;

void WDG_Heartbeat(WDG_Task_t task);
void WDG_Monitor_Check(void);
void WDG_ReportReset(void);

/* 初始化调试暂停等 IWDG 相关行为；必须在 main 初始化阶段调用。 */
void bsp_wdg_init(void);

/* 喂一次 IWDG1（约 2s 超时）。 */
void bsp_wdg_feed(void);

#ifdef __cplusplus
}
#endif

#endif /* H7_PREPARED_DEVELOPMENT_BSP_WDG_H */
