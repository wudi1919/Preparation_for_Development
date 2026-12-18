#pragma once
#include <stdint.h>

typedef enum { SPI_IDLE, SPI_PENDING, SPI_DONE, SPI_FAILED } BMI088_IO;
void BMI088_BusInit(void);
void BMI088_BusRecover(void);
BMI088_IO BMI088_BusState(void);
/* value == NULL 读取，写入时立即复制 value。接收缓冲区必须持续有效。 */
void BMI088_Transfer(uint8_t gyro, uint8_t reg, const uint8_t *value,
                     uint8_t *result, uint8_t length);
void BMI088_StartSample(uint8_t *accel, uint8_t *gyro, uint8_t *temp);