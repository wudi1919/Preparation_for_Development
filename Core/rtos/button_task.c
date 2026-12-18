#include "rtos_tasks.h"
#include "main.h"
#include "cmsis_os2.h"
#include "Alarm.h"

#define BUTTON_POLL_MS     10U
#define BUTTON_DEBOUNCE_MS 20U
#define BUTTON_LONG_MS   2000U

static void Button_Update(uint8_t down, uint32_t now)
{
    static uint8_t raw, pressed, long_sent;
    static uint32_t changed, started;
    if (raw != down) {
        raw = down;
        changed = now;
    }
    if (pressed != raw && now - changed >= BUTTON_DEBOUNCE_MS) {
        pressed = raw;
        if (pressed) {
            started = changed;
            long_sent = 0;
        } else if (!long_sent) {
            if (changed - started >= BUTTON_LONG_MS) Alarm_ClearAll();
            else Alarm_MuteCurrent();
        }
    }
    if (pressed && raw && !long_sent && now - started >= BUTTON_LONG_MS) {
        long_sent = 1;
        Alarm_ClearAll();
    }
}

void Button_Task(void *argument)
{
    (void)argument;
    /* DM-MC-Board02 板载用户键，配套 KEY 例程使用 PA15，低电平有效。 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef pin = {0};
    pin.Pin = GPIO_PIN_15;
    pin.Mode = GPIO_MODE_INPUT;
    pin.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &pin);
    for (;;) {
        Button_Update(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_RESET, HAL_GetTick());
        osDelay(BUTTON_POLL_MS);
    }
}