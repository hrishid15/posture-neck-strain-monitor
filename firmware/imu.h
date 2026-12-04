#ifndef IMU_H
#define IMU_H

#include <stdint.h>

// works with either an ICM-42670-P or a BMI323, found automatically in imu_init
// i2c addresses set by AD0 pin: GND on torso board, 3.3V on glasses board
#define IMU_TORSO_ADDR 0x68
#define IMU_HEAD_ADDR  0x69

// accel in g, gyro in deg/s
typedef struct {
    float ax, ay, az;
    float gx, gy, gz;
} ImuData;

// init and read return 0 if ok, -1 on i2c error
int imu_init(uint8_t addr);
void imu_sleep(uint8_t addr);
int imu_read(uint8_t addr, ImuData *d);

// "ICM-42670-P" or "BMI323", whichever imu_init found at this address
const char *imu_chip_name(uint8_t addr);

#endif
