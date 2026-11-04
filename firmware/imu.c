#include "main.h"
#include "imu.h"

// ICM-42670-P register addresses from the datasheet
#define REG_ACCEL_DATA_X1 0x0B
#define REG_PWR_MGMT0     0x1F
#define REG_GYRO_CONFIG0  0x20
#define REG_ACCEL_CONFIG0 0x21
#define REG_GYRO_CONFIG1  0x23
#define REG_ACCEL_CONFIG1 0x24
#define REG_WHO_AM_I      0x75

// 0x49 = +-500 dps at 100 Hz, 0x69 = +-2 g at 100 Hz, 0x05 = 34 Hz filter (closest to 40 Hz)
// 0x0F = accel + gyro in low noise mode, 0x67 = expected chip id
#define GYRO_500DPS_100HZ 0x49
#define ACCEL_2G_100HZ    0x69
#define FILTER_BW_34HZ    0x05
#define ACCEL_GYRO_LN     0x0F
#define WHO_AM_I_VALUE    0x67

// counts per unit: 32768 / 2 g and 32768 / 500 dps
#define ACCEL_LSB_PER_G   16384.0f
#define GYRO_LSB_PER_DPS  65.5f

extern I2C_HandleTypeDef hi2c1;

static int write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
    if (HAL_I2C_Mem_Write(&hi2c1, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10) != HAL_OK)
        return -1;
    return 0;
}

static int read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (HAL_I2C_Mem_Read(&hi2c1, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, buf, len, 10) != HAL_OK)
        return -1;
    return 0;
}

static void set_filter(uint8_t addr, uint8_t reg)
{
    uint8_t val;

    // filter is bits 2:0, keep the other bits as they were
    if (read_regs(addr, reg, &val, 1) == 0)
        write_reg(addr, reg, (val & 0xF8) | FILTER_BW_34HZ);
}

int imu_init(uint8_t addr)
{
    uint8_t id = 0;

    // make sure the right chip is there
    if (read_regs(addr, REG_WHO_AM_I, &id, 1) != 0 || id != WHO_AM_I_VALUE)
        return -1;

    // ranges, data rate, filters
    write_reg(addr, REG_GYRO_CONFIG0, GYRO_500DPS_100HZ);
    write_reg(addr, REG_ACCEL_CONFIG0, ACCEL_2G_100HZ);
    set_filter(addr, REG_GYRO_CONFIG1);
    set_filter(addr, REG_ACCEL_CONFIG1);

    // turn sensors on, gyro needs ~45 ms to start
    write_reg(addr, REG_PWR_MGMT0, ACCEL_GYRO_LN);
    HAL_Delay(50);
    return 0;
}

void imu_sleep(uint8_t addr)
{
    write_reg(addr, REG_PWR_MGMT0, 0x00);
}

int imu_read(uint8_t addr, ImuData *d)
{
    uint8_t b[12];

    // 6 axes x 2 bytes, accel then gyro
    if (read_regs(addr, REG_ACCEL_DATA_X1, b, 12) != 0)
        return -1;

    // high byte first, signed 16 bit, then convert to g and deg/s
    d->ax = (int16_t)((b[0] << 8) | b[1]) / ACCEL_LSB_PER_G;
    d->ay = (int16_t)((b[2] << 8) | b[3]) / ACCEL_LSB_PER_G;
    d->az = (int16_t)((b[4] << 8) | b[5]) / ACCEL_LSB_PER_G;
    d->gx = (int16_t)((b[6] << 8) | b[7]) / GYRO_LSB_PER_DPS;
    d->gy = (int16_t)((b[8] << 8) | b[9]) / GYRO_LSB_PER_DPS;
    d->gz = (int16_t)((b[10] << 8) | b[11]) / GYRO_LSB_PER_DPS;
    return 0;
}
