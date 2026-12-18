#pragma once
#include <stdint.h>

/* 无符号差值允许毫秒计数器回绕。 */
uint8_t BSP_Elapsed(uint32_t now, uint32_t start, uint32_t delay_ms);