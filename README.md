# Posture & Neck Strain Monitor

Firmware for our ECE 445 senior design project: a wearable that uses two IMUs (one on your glasses, one on your collar) to tell when your head has tilted forward or sideways relative to your torso and buzzes you if you hold it for 10 seconds.

**Team:** Hrishikesh Deshpande, Praveen Madan, Heet Chauhan

## How it works

1. Each IMU is read over I2C at 100 Hz. The collar board has a BMI323 fitted in place of the schematic's ICM-42670-P (same pads, same addresses); `imu.c` works out which chip is at each address and handles both.
2. For each sensor, a complementary filter combines accel and gyro to track which way is "up" in that chip's own axes.
3. Calibration records where "up" is for each sensor while you sit straight. From then on each sensor reports how far it has tilted forward (pitch) and sideways (roll) from that pose. This works with the boards worn on edge and does not depend on how the chips are rotated on the boards.
4. The strain angle is how far the head is tilted relative to the torso. The two boards never face exactly the same way (the glasses arm angles out from the head, and the head turns), so tilt directions within 35° of each other are treated as the same direction. Leaning the whole body then reads about 0, and tilting only the head or only the torso reads the full angle.
5. If the strain stays at or above 12° for 10 s, the motor buzzes and the red LED blinks. The alert clears once it drops below 10°.

**Mounting:** the collar board sits flat against the chest with the parts facing out, as close to centre as possible. The glasses board sits flat against the side of the head with the cable leaving toward the back, over the ear. It can be on either temple with either face against the head: the firmware takes the connector end as "back". `COLLAR_Z_FORWARD` and `GLASSES_Y_BACK` at the top of `app.c` hold these two assumptions. To check them, watch `make monitor`: leaning your whole upper body forward should make both pitch numbers go positive by about the same amount, so the strain stays near 0. If one goes negative, flip its sign.

**Button:**
- **Long press (2 s):** recalibrate. Let go, sit up straight and stay still. It starts 1 s after you let go and needs 3 s without movement (it starts over if you move). Two short buzzes mean it is done, so you don't have to look down at the LED.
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
| `firmware/imu.c`, `imu.h` | IMU setup and reading (BMI323 or ICM-42670-P, detected automatically) |
| `firmware/app.c`, `app.h` | Filter, state machine, button, motor, LEDs, battery, flash storage |
| `Core/Src/main.c` | Board setup for the collar PCB: clock, pins, I2C, ADC, debug UART, bootloader entry |
| `Core/Src/bringup.c` | Board test that checks each part of the PCB and prints what it sees |
| `Drivers/` | ST's HAL and CMSIS for the STM32L4 (unmodified) |
| `Makefile`, `tools/` | Build, flash over UART, and serial monitor |
| `test/` | Simulation that runs `app.c` on a computer against a simulated wearer |

## Build and flash (no IDE, no ST-Link)

The collar board uses an **STM32L452RCT6** (256 KB flash). USB-C is power only and
there is no ST-Link in the loop, so firmware goes in through the UART header (J6)
using the chip's built in bootloader.

**One time setup (Mac):**

1. ARM compiler: download the Arm GNU Toolchain (`arm-none-eabi`, macOS Apple Silicon)
   and unpack it into `~/toolchains/`. The Makefile expects version 14.2.rel1 there;
   set `TOOLCHAIN=` if yours is somewhere else.
2. Flasher: `brew install stm32flash`

**Wiring** (3.3 V USB to serial adapter, board powered from its own battery):

| J6 pin | Board signal | Adapter |
|---|---|---|
| 1 | 3V3 | leave unconnected |
| 2 | GND | GND |
| 3 | UART TX (PA2) | RX |
| 4 | UART RX (PA3) | TX |

**Commands:**

```
make bringup          # build the board test
make flash-bringup    # flash the board test
make monitor          # watch what the board prints (115200 baud)
make                  # build the real firmware
make flash            # flash the real firmware
make test             # run the posture math on this computer, no board needed
```

**Getting the chip into its bootloader** (needed before any flash):

- Brand new blank chip: it is already there, just flash.
- Our firmware is running: just flash. The flasher knocks on the UART, the
  firmware reboots into the bootloader, and the retry goes through.
- Anything else: power off, hold the button, power on, release, then flash.
- Last resort: power off, bridge BOOT0 (R10) to 3V3 (TP2), power on, flash.

After the very first flash on a blank chip, switch the board off and on once.

## Debug output and verification

`make monitor` shows what the firmware prints. These are the parts the verification tests use:

- **At start-up:** `saved baseline: ...` prints the calibration loaded from flash. `new baseline: ...` prints the same numbers right after a calibration, so the two can be compared across a power cycle.
- **Twice a second:** state, head pitch and roll, collar pitch and roll, strain, and `loop`, the longest 10 ms cycle since the last line.
- **On every state change:** a line with the time, for example `[  83.21 s] TIMING -> ALERTING`, so trials can be scored from the log.
- **Loop timing on a scope:** PB3 is high while each cycle's work runs. It comes out on pad 6 of the SWD header J3 (SWO, the middle pad of the row nearest the top edge), with ground on pads 3, 5 and 9. Debug printing is outside the timed part.

Both IMUs run at ±4 g, ±500 °/s and 100 Hz.

## Notes

- **Testing without a battery:** set `BATT_CHECK` to `0` in `app.c`, otherwise it reads a low voltage and goes straight to low battery mode.
- **Calibration storage:** it's saved in the last flash page (`0x0803F800` on the 256 KB chip), so it survives power off and reflashing.
- **Register values:** the BMI323 settings in `imu.c` are tested on the collar board. The ICM-42670-P settings have not been tried on a real chip and should be double checked against its datasheet if one is ever fitted.
- **Not done yet:** the BLE logging extra goal.
