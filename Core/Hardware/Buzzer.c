#include "Buzzer.h"
#include "cmsis_os2.h"

/* 启动乐谱《兰花草》完整旋律与尾奏，单位 {Hz, 毫秒}，0 Hz 表示休止。
 * 删除花括号内的音符即可跳过音乐任务，不影响两声启动提示。 */
typedef struct { uint16_t hz, ms; } Note;
static const Note startup_music[] = {
    /* 2/4 拍，每小节 1250 ms，共 20 小节。 */
    {880,313},  {1319,312}, {1319,313}, {1319,312},
    {1319,938}, {1175,312},
    {1047,469}, {1175,156}, {1047,313}, {988,312},
    {880,938},  {0,312},
    {1760,313}, {1760,312}, {1760,313}, {1760,312},
    {1760,938}, {1568,312},
    {1319,313}, {1568,312}, {1568,313}, {1480,312},
    {1319,1250},

    /* 第 9~16 小节 */
    {1319,313}, {1760,312}, {1760,313}, {1568,312},
    {1319,938}, {1175,312},
    {1047,469}, {1175,156}, {1047,313}, {988,312},
    {880,938},  {1319,312},
    {1319,313}, {1047,312}, {1047,313}, {988,312},
    {880,938},  {1319,312},
    {1175,469}, {1047,156}, {988,313},  {784,312},
    {880,1250},

    /* 第 17~20 小节：尾奏 */
    {1319,313}, {1047,312}, {1047,313}, {988,312},
    {880,938},  {1319,312},
    {1175,313}, {1175,312}, {784,313},  {988,312},
    {880,1250},
};

#define MUSIC_COUNT (sizeof(startup_music) / sizeof(startup_music[0]))
static volatile uint8_t music_playing;

/* APB1 定时器时钟 240 MHz，预分频 25。换频时同步装载 ARR 和 CCR2。 */
static void Tone(uint32_t period, uint32_t compare)
{
    __HAL_TIM_SET_AUTORELOAD(&htim12, period - 1U);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, compare);
    htim12.Instance->EGR = TIM_EGR_UG;
}

static void MusicTask(void *argument)
{
    (void)argument;
    /* HAL 的 SET_AUTORELOAD 宏同时改写 Init.Period，换频前保存报警周期。 */
    const uint32_t alarm_period = __HAL_TIM_GET_AUTORELOAD(&htim12) + 1U;
    uint32_t clock = (2U * HAL_RCC_GetPCLK1Freq()) / (htim12.Init.Prescaler + 1U);
    uint32_t end = osKernelGetTickCount();
    for (const Note *n = startup_music; n != startup_music + MUSIC_COUNT; ++n) {
        if (!n->ms) continue;
        uint32_t period = n->hz ? (clock + n->hz / 2U) / n->hz : 0U;
        uint32_t ticks = ((uint32_t)n->ms * osKernelGetTickFreq() + 999U) / 1000U;
        end += ticks;
        if (period >= 2U && period <= 65536U) {
            Tone(period, period / 2U);
            /* 在音符末尾短暂静音，让相同音高也能听出节拍。 */
            if (ticks > 20U) {
                osDelayUntil(end - 15U);
                __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
            }
        }
        osDelayUntil(end);
        __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
    }
    Tone(alarm_period, 0U);
    music_playing = 0U;
    osThreadExit();
}

void Buzzer_StartMusic(void)
{
    static const osThreadAttr_t attr = {
        .name = "Music", .stack_size = 1024U, .priority = osPriorityBelowNormal
    };
    if (!MUSIC_COUNT || music_playing) return;
    music_playing = 1U;
    if (osThreadNew(MusicTask, NULL, &attr) == NULL) music_playing = 0U;
}

/* 除一次性乐曲外，Monitor 负责推进提示音和报警。 */
static uint32_t started;
static uint16_t duration;
static uint8_t count;

static void Output(uint8_t on)
{
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, on ? 1000U : 0U);
}

void Buzzer_Init(void)
{
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
    Buzzer_Off();
}

void Buzzer_On(void)  { count = 0; Output(1); }
void Buzzer_Off(void) { count = 0; Output(0); }

static void Start(uint16_t ms, uint8_t times)
{
    started = HAL_GetTick();
    duration = ms;
    count = ms ? times : 0U;
    Output(count != 0U);
}

void Buzzer_Beep(uint16_t ms) { Start(ms, 1U); }
void Buzzer_Alarm(uint8_t ms, uint8_t times) { Start(ms, times); }
uint8_t Buzzer_Busy(void) { return music_playing || count != 0U; }

void Buzzer_Process(void)
{
    if (!count) return;
    uint32_t phase = (HAL_GetTick() - started) / duration;
    if (phase >= 2U * count) Buzzer_Off();
    else Output((phase & 1U) == 0U);
}