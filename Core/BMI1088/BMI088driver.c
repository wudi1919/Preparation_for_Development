#include "BMI088driver.h"
#include "BMI088reg.h"
#include "BMI088Middleware.h"
#include "bsp_delay.h"

float BMI088_ACCEL_SEN = BMI088_ACCEL_3G_SEN;
float BMI088_GYRO_SEN = BMI088_GYRO_2000_SEN;

static const uint8_t write_BMI088_accel_reg_data_error[BMI088_WRITE_ACCEL_REG_NUM][3] =
    {
        {BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON, BMI088_ACC_PWR_CTRL_ERROR},
        {BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE, BMI088_ACC_PWR_CONF_ERROR},
        {BMI088_ACC_CONF,  BMI088_ACC_NORMAL| BMI088_ACC_800_HZ | BMI088_ACC_CONF_MUST_Set, BMI088_ACC_CONF_ERROR},
        {BMI088_ACC_RANGE, BMI088_ACC_RANGE_3G, BMI088_ACC_RANGE_ERROR},
        {BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW, BMI088_INT1_IO_CTRL_ERROR},
        {BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT, BMI088_INT_MAP_DATA_ERROR}

};
static const uint8_t write_BMI088_gyro_reg_data_error[BMI088_WRITE_GYRO_REG_NUM][3] =
    {
        {BMI088_GYRO_RANGE, BMI088_GYRO_2000, BMI088_GYRO_RANGE_ERROR},
        {BMI088_GYRO_BANDWIDTH, BMI088_GYRO_1000_116_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set, BMI088_GYRO_BANDWIDTH_ERROR},
        {BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, BMI088_GYRO_LPM1_ERROR},
        {BMI088_GYRO_CTRL, BMI088_DRDY_ON, BMI088_GYRO_CTRL_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_CONF, BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW, BMI088_GYRO_INT3_INT4_IO_CONF_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, BMI088_GYRO_INT3_INT4_IO_MAP_ERROR}

};

/* IMU 任务每毫秒推进一次。初始化阶段按表写入并读回，采样由中断串联。 */
typedef enum { PROBE, CHIP_RESET, CHECK_ID, CONFIG_WRITE, CONFIG_READ, SAMPLE } Phase;
static Phase phase;
static uint8_t gyro_chip, step, index_reg, result, pending;
static uint8_t acc_buf[6], gyro_buf[8], temp_buf[2];
static uint32_t issued, wait_ms;
volatile uint32_t bmi088_errors;
volatile uint32_t bmi088_samples;

static void Restart(uint32_t now, uint32_t pause)
{
    phase = PROBE;
    gyro_chip = step = index_reg = pending = 0;
    issued = now;
    wait_ms = pause;
}

void BMI088_Start(uint32_t now)
{
    BMI088_BusInit();
    Restart(now, 2U);
}

static int16_t Read16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void Decode(bmi088_real_data_t *out)
{
    for (unsigned i = 0; i < 3; ++i) {
        out->accel[i] = Read16(acc_buf + 2*i) * BMI088_ACCEL_SEN;
        out->gyro[i] = Read16(gyro_buf + 2 + 2*i) * BMI088_GYRO_SEN;
    }
    int raw = (temp_buf[0] << 3) | (temp_buf[1] >> 5);
    if (raw > 1023) raw -= 2048;
    out->temp = raw * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
    ++bmi088_samples;
}

static uint8_t Complete(bmi088_real_data_t *out)
{
    switch (phase) {
    case PROBE:
        if (++step == 2) { phase = CHIP_RESET; step = 0; }
        break;
    case CHIP_RESET:
        phase = CHECK_ID;
        break;
    case CHECK_ID:
        if (++step < 2) break;
        if (result != (gyro_chip ? BMI088_GYRO_CHIP_ID_VALUE : BMI088_ACC_CHIP_ID_VALUE))
            return 0;
        phase = CONFIG_WRITE;
        break;
    case CONFIG_WRITE:
        phase = CONFIG_READ;
        break;
    case CONFIG_READ:
        if (result != (gyro_chip ? write_BMI088_gyro_reg_data_error[index_reg][1]
                                 : write_BMI088_accel_reg_data_error[index_reg][1])) return 0;
        if (++index_reg < (gyro_chip ? BMI088_WRITE_GYRO_REG_NUM : BMI088_WRITE_ACCEL_REG_NUM)) {
            phase = CONFIG_WRITE;
        } else if (!gyro_chip) {
            gyro_chip = 1;
            index_reg = step = 0;
            phase = PROBE;
        } else phase = SAMPLE;
        break;
    case SAMPLE:
        if (gyro_buf[0] != BMI088_GYRO_CHIP_ID_VALUE) return 0;
        Decode(out);
        break;
    }
    return 1;
}

static void Issue(uint32_t now, uint32_t period_ms)
{
    issued = now;
    pending = 1;
    wait_ms = 2U; /* 跨过至少一个完整毫秒，满足寄存器间隔。 */
    switch (phase) {
    case PROBE:
    case CHECK_ID:
        BMI088_Transfer(gyro_chip, gyro_chip ? BMI088_GYRO_CHIP_ID : BMI088_ACC_CHIP_ID,
                        NULL, &result, 1);
        break;
    case CHIP_RESET: {
        uint8_t reset = gyro_chip ? BMI088_GYRO_SOFTRESET_VALUE : BMI088_ACC_SOFTRESET_VALUE;
        BMI088_Transfer(gyro_chip, gyro_chip ? BMI088_GYRO_SOFTRESET : BMI088_ACC_SOFTRESET,
                        &reset, NULL, 1);
        wait_ms = BMI088_LONG_DELAY_TIME + 1U;
        break;
    }
    case CONFIG_WRITE:
    case CONFIG_READ: {
        const uint8_t *reg = gyro_chip ? write_BMI088_gyro_reg_data_error[index_reg]
                                       : write_BMI088_accel_reg_data_error[index_reg];
        if (phase == CONFIG_WRITE) BMI088_Transfer(gyro_chip, reg[0], &reg[1], NULL, 1);
        else BMI088_Transfer(gyro_chip, reg[0], NULL, &result, 1);
        break;
    }
    case SAMPLE:
        BMI088_StartSample(acc_buf, gyro_buf, temp_buf);
        wait_ms = period_ms;
        break;
    }
}

uint8_t BMI088_Poll(uint32_t now, uint32_t period_ms, bmi088_real_data_t *out)
{
    uint8_t fresh = 0;
    if (pending) {
        BMI088_IO io = BMI088_BusState();
        if (io == SPI_PENDING && !BSP_Elapsed(now, issued, 5U)) return 0;
        pending = 0;
        fresh = phase == SAMPLE;
        if (io != SPI_DONE || !Complete(out)) {
            ++bmi088_errors;
            if (io != SPI_DONE) BMI088_BusRecover();
            Restart(now, 250U);
            return 0;
        }
    }
    if (BSP_Elapsed(now, issued, wait_ms)) Issue(now, period_ms);
    return fresh;
}