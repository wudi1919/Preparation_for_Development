#include "Alarm.h"
#include "FreeRTOS.h"
#include "task.h"

/* active 是物理故障；短按只静音，长按还清除对外报告。恢复后自动重新布防。 */
static uint32_t active_mask, muted_mask, cleared_mask;
static volatile uint32_t reported_mask, audible_mask;

static void Publish(void)
{
    reported_mask = active_mask & ~cleared_mask;
    audible_mask = reported_mask & ~muted_mask;
}

uint32_t Alarm_Update(uint32_t sources, uint32_t active)
{
    taskENTER_CRITICAL();
    active_mask = (active_mask & ~sources) | (active & sources);
    muted_mask &= active_mask;
    cleared_mask &= active_mask;
    Publish();
    uint32_t reported = reported_mask & sources;
    taskEXIT_CRITICAL();
    return reported;
}

void Alarm_MuteCurrent(void)
{
    taskENTER_CRITICAL();
    muted_mask = active_mask;
    Publish();
    taskEXIT_CRITICAL();
}

void Alarm_ClearAll(void)
{
    taskENTER_CRITICAL();
    cleared_mask = muted_mask = active_mask;
    Publish();
    taskEXIT_CRITICAL();
}

uint32_t Alarm_Audible(void) { return audible_mask; }
uint32_t Alarm_Reported(void) { return reported_mask; }