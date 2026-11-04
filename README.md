# Posture & Neck Strain Monitor

Firmware for our ECE 445 senior design project: a wearable that uses two IMUs (one on your glasses, one on your collar) to tell when your head has tilted forward or sideways relative to your torso and buzzes you if you hold it for 10 seconds.

**Team:** Hrishikesh Deshpande, Praveen Madan, Heet Chauhan

## How it works

1. Each ICM-42670-P IMU is read over I2C at 100 Hz.
2. A complementary filter combines accel and gyro into a pitch and roll angle per sensor.
3. Head angle minus torso angle, minus the calibrated baseline, gives the strain angle.
4. If the strain stays at or above 12° for 10 s, the motor buzzes and the red LED blinks. The alert clears once it drops below 10°.

**Button:**
- **Long press (2 s):** recalibrate. Sit up straight and stay still for 3 s.
- **Short press:** mute for 30 min, or silence an active alert. Press again to unmute.

**LEDs:**

| Pattern | Meaning |
|---|---|
| Slow green blink | Monitoring |
| Fast green blink | Calibrating |
| Red blink | Alert |
| Green and red alternating | Muted |
| Double red blink | Low battery |

The motor is limited to 3 s of buzzing per 60 s. Below 3.65 V the device shuts off the motor and IMUs, and it resumes once the battery is charged above 3.85 V.

## Files

| File | What it does |
|---|---|
| `firmware/imu.c`, `imu.h` | ICM-42670-P setup and reading |
| `firmware/app.c`, `app.h` | Filter, state machine, button, motor, LEDs, battery, flash storage |

## Setup (STM32CubeIDE)

1. Make a new STM32CubeMX project for the **STM32L452RE** (or the NUCLEO-L452RE-P board).
2. Configure the peripherals:
   - **I2C1** on PB8 (SCL) / PB9 (SDA), Fast Mode 400 kHz
   - **ADC1** on PA0
   - **PC13** as GPIO input (button, active low)
   - **PA4** (red LED), **PA5** (green LED), **PA6** (motor) as GPIO outputs with the output level set to **High**, since the MOSFETs turn on when the pin is low
3. Copy the files from `firmware/` into `Core/Src` and `Core/Inc`.
4. In the generated `main.c`, add `#include "app.h"` and call the app:

   ```c
   app_init();
   while (1)
   {
       app_loop();
   }
   ```

## Notes

- **Nucleo testing:** set `BATT_CHECK` to `0` in `app.c`. The Nucleo has no battery divider, so it would read a low voltage and go straight to low battery mode.
- **Calibration storage:** it's saved in the last flash page (`0x0807F800`), so it survives power off.
- **Register values:** the IMU register values in `imu.c` should be double checked against the ICM-42670-P datasheet.
- **Not done yet:** the BLE logging extra goal.
