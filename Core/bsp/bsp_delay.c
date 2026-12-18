#include "bsp_delay.h"

uint8_t BSP_Elapsed(uint32_t now, uint32_t start, uint32_t delay_ms)
{
    return (uint32_t)(now - start) >= delay_ms;
}