#include "main.h"
#include "imu.h"

// two imu chips fit the same pads and use the same i2c addresses:
//   ICM-42670-P (TDK)   what the schematic calls for
//   BMI323 (Bosch)      what is actually soldered on the collar board
// imu_init works out which one is at each address, so either board can have either chip.
// both are set to +-4 g, +-500 dps, 100 Hz, so the numbers that come out are the same.

#define CHIP_NONE 0
#define CHIP_ICM  1
#define CHIP_BMI  2

// counts per unit: 32768 / 4 g and 32768 / 500 dps
#define ACCEL_LSB_PER_G   8192.0f
#define GYRO_LSB_PER_DPS  65.536f

// ---- ICM-42670-P registers (8 bit) ----
#define ICM_ACCEL_DATA_X1 0x0B
#define ICM_PWR_MGMT0     0x1F
#define ICM_GYRO_CONFIG0  0x20
#define ICM_ACCEL_CONFIG0 0x21
#define ICM_GYRO_CONFIG1  0x23
#define ICM_ACCEL_CONFIG1 0x24
#define ICM_WHO_AM_I      0x75

// 0x49 = +-500 dps at 100 Hz, 0x49 = +-4 g at 100 Hz, 0x05 = 34 Hz filter (closest to 40 Hz)
// 0x0F = accel + gyro in low noise mode, 0x67 = expected chip id
#define ICM_GYRO_500DPS_100HZ 0x49
#define ICM_ACCEL_4G_100HZ    0x49
#define ICM_FILTER_BW_34HZ    0x05
#define ICM_ACCEL_GYRO_LN     0x0F
#define ICM_WHO_AM_I_VALUE    0x67

// ---- BMI323 registers (16 bit, low byte first) ----
#define BMI_CHIP_ID    0x00
#define BMI_ACC_DATA_X 0x03
#define BMI_ACC_CONF   0x20
#define BMI_GYR_CONF   0x21

// conf bits: 14:12 mode (4 = normal, 0 = off), 7 filter (0 = half the data rate = 50 Hz),
// 6:4 range (accel 1 = +-4 g, gyro 2 = +-500 dps), 3:0 data rate (8 = 100 Hz)
// 0x4018 = accel normal mode, +-4 g, 100 Hz.  0x4028 = gyro normal mode, +-500 dps, 100 Hz
#define BMI_ACC_4G_100HZ     0x4018
#define BMI_GYR_500DPS_100HZ 0x4028
#define BMI_ACC_OFF          0x0018
#define BMI_GYR_OFF          0x0028
#define BMI_CHIP_ID_VALUE    0x43

extern I2C_HandleTypeDef hi2c1;

// which chip is at 0x68 and at 0x69
static uint8_t chip[2];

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

// bmi323 registers are 2 bytes each
static int bmi_write(uint8_t addr, uint8_t reg, uint16_t val)
{
    uint8_t b[2] = { val & 0xFF, val >> 8 };

    if (HAL_I2C_Mem_Write(&hi2c1, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, b, 2, 10) != HAL_OK)
        return -1;
    return 0;
}

// the bmi323 sends 2 junk bytes before the real data on every i2c read
static int bmi_read(uint8_t addr, uint8_t reg, int16_t *words, uint16_t count)
{
    uint8_t b[2 + 12];
    uint16_t i;

    if (count > 6 || read_regs(addr, reg, b, 2 + count * 2) != 0)
        return -1;
    for (i = 0; i < count; i++)
        words[i] = (int16_t)(b[2 + i * 2] | (b[3 + i * 2] << 8));
    return 0;
}

static uint8_t detect(uint8_t addr)
{
    uint8_t id = 0;
    int16_t word = 0;

    if (read_regs(addr, ICM_WHO_AM_I, &id, 1) == 0 && id == ICM_WHO_AM_I_VALUE)
        return CHIP_ICM;
    if (bmi_read(addr, BMI_CHIP_ID, &word, 1) == 0 && (word & 0xFF) == BMI_CHIP_ID_VALUE)
        return CHIP_BMI;
    return CHIP_NONE;
}

static void icm_set_filter(uint8_t addr, uint8_t reg)
{
    uint8_t val;

    // filter is bits 2:0, keep the other bits as they were
    if (read_regs(addr, reg, &val, 1) == 0)
        write_reg(addr, reg, (val & 0xF8) | ICM_FILTER_BW_34HZ);
}

int imu_init(uint8_t addr)
{
    uint8_t kind = detect(addr);

    chip[addr & 1] = kind;
    if (kind == CHIP_NONE)
        return -1;

    if (kind == CHIP_ICM) {
        // ranges, data rate, filters, then sensors on
        write_reg(addr, ICM_GYRO_CONFIG0, ICM_GYRO_500DPS_100HZ);
        write_reg(addr, ICM_ACCEL_CONFIG0, ICM_ACCEL_4G_100HZ);
        icm_set_filter(addr, ICM_GYRO_CONFIG1);
        icm_set_filter(addr, ICM_ACCEL_CONFIG1);
        write_reg(addr, ICM_PWR_MGMT0, ICM_ACCEL_GYRO_LN);
    } else {
        // range, data rate and "on" are all in the one conf register per sensor
        if (bmi_write(addr, BMI_ACC_CONF, BMI_ACC_4G_100HZ) != 0 ||
            bmi_write(addr, BMI_GYR_CONF, BMI_GYR_500DPS_100HZ) != 0)
            return -1;
    }

    // gyro needs ~45 ms to start
    HAL_Delay(50);
    return 0;
}

void imu_sleep(uint8_t addr)
{
    if (chip[addr & 1] == CHIP_ICM) {
        write_reg(addr, ICM_PWR_MGMT0, 0x00);
    } else if (chip[addr & 1] == CHIP_BMI) {
        bmi_write(addr, BMI_ACC_CONF, BMI_ACC_OFF);
        bmi_write(addr, BMI_GYR_CONF, BMI_GYR_OFF);
    }
}

int imu_read(uint8_t addr, ImuData *d)
{
    uint8_t b[12];
    int16_t w[6];
    int i;

    // 6 axes x 2 bytes, accel then gyro, on both chips
    if (chip[addr & 1] == CHIP_ICM) {
        if (read_regs(addr, ICM_ACCEL_DATA_X1, b, 12) != 0)
            return -1;
        // this chip sends the high byte first
        for (i = 0; i < 6; i++)
            w[i] = (int16_t)((b[i * 2] << 8) | b[i * 2 + 1]);
    } else if (chip[addr & 1] == CHIP_BMI) {
        if (bmi_read(addr, BMI_ACC_DATA_X, w, 6) != 0)
            return -1;
    } else {
        return -1;
    }

    // signed 16 bit counts to g and deg/s
    d->ax = w[0] / ACCEL_LSB_PER_G;
    d->ay = w[1] / ACCEL_LSB_PER_G;
    d->az = w[2] / ACCEL_LSB_PER_G;
    d->gx = w[3] / GYRO_LSB_PER_DPS;
    d->gy = w[4] / GYRO_LSB_PER_DPS;
    d->gz = w[5] / GYRO_LSB_PER_DPS;
    return 0;
}

const char *imu_chip_name(uint8_t addr)
{
    if (chip[addr & 1] == CHIP_ICM)
        return "ICM-42670-P";
    if (chip[addr & 1] == CHIP_BMI)
        return "BMI323";
    return "unknown";
}
