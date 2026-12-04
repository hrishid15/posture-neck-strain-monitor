// board bring-up test, built with "make bringup"
// checks every part of the collar pcb one at a time and prints what it sees
// on the debug uart (J6, 115200 baud). flash this before the real app.
//
//   leds:   green and red take turns every half second
//   button: hold it and the motor runs (2 s max)
//   motor:  also gives one short buzz whenever the glasses imu starts answering
//   uart:   'm' buzz the motor, 'l' hold both leds on, 's' scan the i2c bus, 'h' help
//           'd' / 'w' dump the imu registers as bytes / as 16 bit words
#ifdef BRINGUP

#include <stdio.h>
#include <math.h>
#include "main.h"
#include "imu.h"

#define MOTOR_MAX_TICKS 200

static void output(GPIO_TypeDef *port, uint16_t pin, int on)
{
    // p-mosfets so low = on
    HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static uint32_t battery_raw(void)
{
    uint32_t raw;

    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    raw = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return raw;
}

static void i2c_scan(void)
{
    uint8_t addr;
    int found = 0;

    printf("i2c scan:");
    for (addr = 0x08; addr < 0x78; addr++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 2, 5) == HAL_OK) {
            printf(" 0x%02X", addr);
            found++;
        }
    }
    printf(found ? "\r\n" : " nothing answered\r\n");
    printf("  expected: 0x68 (collar imu) and 0x69 (glasses imu)\r\n");
}

// prints one imu's status, returns 1 if it is set up and giving data
static int imu_report(const char *name, uint8_t addr, int ready)
{
    ImuData d;
    float mag;

    if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 2, 5) != HAL_OK) {
        printf("  %-7s 0x%02X  NO ANSWER\r\n", name, addr);
        return 0;
    }

    // set it up the first time we see it, and again if it dropped off the bus
    if (!ready) {
        if (imu_init(addr) != 0) {
            printf("  %-7s 0x%02X  answers but is not a chip we know, or setup failed (try 'd' and 'w')\r\n", name, addr);
            return 0;
        }
        printf("  %-7s 0x%02X  found a %s\r\n", name, addr, imu_chip_name(addr));
    }
    if (imu_read(addr, &d) != 0) {
        printf("  %-7s 0x%02X  set up but read failed\r\n", name, addr);
        return 0;
    }

    // sitting still: accel length should be about 1.00 g and gyro near 0
    mag = sqrtf(d.ax * d.ax + d.ay * d.ay + d.az * d.az);
    printf("  %-7s 0x%02X  accel %+.2f %+.2f %+.2f g (len %.2f)  gyro %+7.1f %+7.1f %+7.1f dps\r\n",
           name, addr, d.ax, d.ay, d.az, mag, d.gx, d.gy, d.gz);
    return 1;
}

// prints registers 0x00-0x7F of one i2c device, for working out what chip it is
static void i2c_dump(uint8_t addr)
{
    uint8_t reg, val;

    if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 2, 5) != HAL_OK) {
        printf("dump 0x%02X: no answer\r\n", addr);
        return;
    }
    printf("dump 0x%02X:", addr);
    for (reg = 0; reg < 0x80; reg++) {
        if (reg % 16 == 0)
            printf("\r\n  %02X:", reg);
        if (HAL_I2C_Mem_Read(&hi2c1, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 10) == HAL_OK)
            printf(" %02X", val);
        else
            printf(" --");
    }
    printf("\r\n");
}

// same dump but for chips with 16 bit registers that send 2 dummy bytes first
// (bosch bmi323 style)
static void i2c_dump_words(uint8_t addr)
{
    uint8_t reg, b[4];

    if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 2, 5) != HAL_OK) {
        printf("word dump 0x%02X: no answer\r\n", addr);
        return;
    }
    printf("word dump 0x%02X:", addr);
    for (reg = 0; reg < 0x80; reg++) {
        if (reg % 8 == 0)
            printf("\r\n  %02X:", reg);
        if (HAL_I2C_Mem_Read(&hi2c1, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, b, 4, 10) == HAL_OK)
            printf(" %02X%02X", b[3], b[2]);
        else
            printf(" ----");
    }
    printf("\r\n");
}

// bmi323 only: reads the chip's own clock a few times, 20 ms apart. one chip gives
// steps that are all about the same. two chips sharing the address give a mess,
// because their answers get mixed together on the wire.
static void clock_test(uint8_t addr)
{
    uint8_t b[6];
    uint32_t now, prev = 0;
    int i;

    printf("clock test 0x%02X, steps should all be about 512:", addr);
    for (i = 0; i < 12; i++) {
        if (HAL_I2C_Mem_Read(&hi2c1, addr << 1, 0x0A, I2C_MEMADD_SIZE_8BIT, b, 6, 10) != HAL_OK) {
            printf(" read failed");
            break;
        }
        now = b[2] | (b[3] << 8) | ((uint32_t)b[4] << 16) | ((uint32_t)b[5] << 24);
        if (i > 0)
            printf(" %ld", (long)(now - prev));
        prev = now;
        HAL_Delay(20);
    }
    printf("\r\n");
}

// what an active low output pin did over the last second
static const char *pin_state(uint32_t went_low, uint32_t went_high, uint16_t pin)
{
    if ((went_low & pin) && (went_high & pin))
        return "switching";
    return (went_low & pin) ? "stuck on (low)" : "off (high)";
}

static void print_help(void)
{
    printf("keys: m = buzz motor, l = hold both leds on, s = scan i2c, d/w = dump imu registers (bytes/words), h = help. hold the button to run the motor.\r\n");
}

void bringup_run(void)
{
    uint32_t last = HAL_GetTick();
    uint32_t tick = 0;
    uint32_t motor_ticks = 0;
    uint32_t held = 0;
    int torso_ok = 0, head_ok = 0;
    int pressed, was_pressed = 0;
    int leds_steady = 0;
    int head_seen, head_was_seen = 0;
    unsigned presses = 0;
    int c;
    uint32_t raw;
    uint32_t pins, went_low = 0, went_high = 0;
    uint16_t flash_kb = *(const uint16_t *)FLASHSIZE_BASE;

    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);

    printf("\r\n=== posture collar bring-up test (built %s %s) ===\r\n", __DATE__, __TIME__);
    printf("chip id 0x%03lX (0x462 = STM32L45x), flash %u KB, reset flags 0x%02lX\r\n",
           (unsigned long)(DBGMCU->IDCODE & DBGMCU_IDCODE_DEV_ID), flash_kb,
           (unsigned long)(RCC->CSR >> 24));
    __HAL_RCC_CLEAR_RESET_FLAGS();
    print_help();
    i2c_scan();

    while (1) {
        // 10 ms tick
        while (HAL_GetTick() - last < 10)
            __WFI();
        last = HAL_GetTick();
        tick++;

        // keyboard commands
        while ((c = debug_getc()) >= 0) {
            if (c == 'm') {
                printf("motor: 300 ms buzz\r\n");
                motor_ticks = 30;
            } else if (c == 's') {
                i2c_scan();
            } else if (c == 't') {
                clock_test(IMU_TORSO_ADDR);
            } else if (c == 'l') {
                leds_steady = !leds_steady;
                printf("leds: %s\r\n", leds_steady ? "both held on (for measuring)" : "taking turns");
            } else if (c == 'd') {
                i2c_dump(IMU_TORSO_ADDR);
                i2c_dump(IMU_HEAD_ADDR);
            } else if (c == 'w') {
                i2c_dump_words(IMU_TORSO_ADDR);
                i2c_dump_words(IMU_HEAD_ADDR);
            } else if (c == 'h' || c == '?') {
                print_help();
            }
        }

        // button runs the motor while held, capped so it cant get stuck on
        pressed = HAL_GPIO_ReadPin(BUTTON_GPIO_PORT, BUTTON_GPIO_PIN) == GPIO_PIN_RESET;
        if (pressed != was_pressed) {
            printf("button %s\r\n", pressed ? "PRESSED" : "released");
            was_pressed = pressed;
            held = 0;
            if (pressed)
                presses++;
        }
        if (pressed && held < MOTOR_MAX_TICKS)
            held++;

        if (motor_ticks > 0)
            motor_ticks--;
        output(MOTOR_GPIO_PORT, MOTOR_GPIO_PIN, motor_ticks > 0 || (pressed && held < MOTOR_MAX_TICKS));

        // leds take turns every 500 ms
        output(GREEN_GPIO_PORT, GREEN_GPIO_PIN, leds_steady || (tick / 50) % 2 == 0);
        output(RED_GPIO_PORT, RED_GPIO_PIN, leds_steady || (tick / 50) % 2 == 1);

        // remember what the led and motor pins really did, read back from the pins
        pins = GPIOA->IDR;
        went_low |= ~pins;
        went_high |= pins;

        // look for the glasses imu 10 times a second and buzz the moment it shows up,
        // so you can press on a suspect joint and feel straight away if that fixed it
        if (tick % 10 == 5) {
            head_seen = HAL_I2C_IsDeviceReady(&hi2c1, IMU_HEAD_ADDR << 1, 1, 2) == HAL_OK;
            if (head_seen && !head_was_seen) {
                printf("glasses imu APPEARED at %lu.%lu s\r\n", (unsigned long)(tick / 100), (unsigned long)(tick % 100 / 10));
                motor_ticks = 30;
            } else if (!head_seen && head_was_seen) {
                printf("glasses imu went away at %lu.%lu s\r\n", (unsigned long)(tick / 100), (unsigned long)(tick % 100 / 10));
            }
            head_was_seen = head_seen;
        }

        // status once a second
        if (tick % 100 == 0) {
            raw = battery_raw();
            printf("[%4lu s] battery %.2f V (adc %lu)  button %s (pressed %u times)\r\n",
                   (unsigned long)(tick / 100), raw * 3.3f / 4095.0f * 2.0f,
                   (unsigned long)raw, pressed ? "down" : "up", presses);
            // leds should say "switching", motor should say "off" unless it just ran
            printf("  pins    green %s, red %s, motor %s\r\n",
                   pin_state(went_low, went_high, GREEN_GPIO_PIN),
                   pin_state(went_low, went_high, RED_GPIO_PIN),
                   pin_state(went_low, went_high, MOTOR_GPIO_PIN));
            went_low = went_high = 0;
            torso_ok = imu_report("collar", IMU_TORSO_ADDR, torso_ok);
            head_ok = imu_report("glasses", IMU_HEAD_ADDR, head_ok);
        }
    }
}

#endif
