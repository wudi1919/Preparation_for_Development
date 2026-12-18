#include "BMI088Middleware.h"
#include "BMI088reg.h"
#include "spi.h"
#include <string.h>

static volatile BMI088_IO state;
static uint8_t tx[10], rx[10];
static uint8_t *dest, *next_gyro, *next_temp;
static uint8_t skip, size;

static void Deselect(void)
{
    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_SET);
}

void BMI088_BusInit(void)
{
    Deselect();
    state = SPI_IDLE;
    HAL_NVIC_SetPriority(SPI2_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(SPI2_IRQn);
}

void BMI088_BusRecover(void)
{
    /* 超时后撤销旧事务，避免迟到的中断写入下一帧。SPI2 仅供 BMI088 使用。 */
    HAL_NVIC_DisableIRQ(SPI2_IRQn);
    Deselect();
    __HAL_RCC_SPI2_FORCE_RESET();
    __HAL_RCC_SPI2_RELEASE_RESET();
    HAL_NVIC_ClearPendingIRQ(SPI2_IRQn);
    MX_SPI2_Init();
    BMI088_BusInit();
}

BMI088_IO BMI088_BusState(void) { return state; }
void SPI2_IRQHandler(void) { HAL_SPI_IRQHandler(&hspi2); }

static void Begin(uint8_t gyro, uint8_t reg, const uint8_t *value,
                  uint8_t *result, uint8_t length)
{
    /* 加速度计读操作有一个额外的 dummy 字节。 */
    skip = (gyro || value) ? 1U : 2U;
    size = length;
    dest = result;
    if (length > sizeof(tx) - skip) { state = SPI_FAILED; return; }
    memset(tx, 0x55, sizeof(tx));
    tx[0] = value ? reg : (reg | 0x80U);
    if (value) tx[1] = *value;
    if (gyro) HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, GPIO_PIN_RESET);
    else HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, GPIO_PIN_RESET);
    state = SPI_PENDING;
    if (HAL_SPI_TransmitReceive_IT(&hspi2, tx, rx, skip + length) != HAL_OK) {
        Deselect();
        state = SPI_FAILED;
    }
}

void BMI088_Transfer(uint8_t gyro, uint8_t reg, const uint8_t *value,
                     uint8_t *result, uint8_t length)
{
    next_gyro = next_temp = NULL;
    Begin(gyro, reg, value, result, length);
}

void BMI088_StartSample(uint8_t *accel, uint8_t *gyro, uint8_t *temp)
{
    next_gyro = gyro;
    next_temp = temp;
    Begin(0, BMI088_ACCEL_XOUT_L, NULL, accel, 6);
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *h)
{
    if (h != &hspi2 || state != SPI_PENDING) return;
    Deselect();
    if (dest) memcpy(dest, rx + skip, size);
    if (next_gyro) {
        uint8_t *buf = next_gyro;
        next_gyro = NULL;
        Begin(1, BMI088_GYRO_CHIP_ID, NULL, buf, 8);
    } else if (next_temp) {
        uint8_t *buf = next_temp;
        next_temp = NULL;
        Begin(0, BMI088_TEMP_M, NULL, buf, 2);
    } else {
        __DMB();
        state = SPI_DONE;
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *h)
{
    if (h != &hspi2) return;
    Deselect();
    state = SPI_FAILED;
}