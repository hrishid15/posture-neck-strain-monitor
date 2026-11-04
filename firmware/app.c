#include <math.h>
#include <string.h>
#include "main.h"
#include "app.h"
#include "imu.h"

#define OUTPUT_PORT   GPIOA
#define MOTOR_PIN     GPIO_PIN_6
#define GREEN_PIN     GPIO_PIN_5
#define RED_PIN       GPIO_PIN_4
#define BUTTON_PORT   GPIOC
#define BUTTON_PIN    GPIO_PIN_13

// 100 Hz sampling, alpha = tau / (tau + dt) with tau = 2 s
// accel ignored when more than 0.05 g off from 1 g, 57.3 = 180 / pi
#define DT            0.01f
#define ALPHA         0.995f
#define ACCEL_GATE_G  0.05f
#define RAD_TO_DEG    57.29578f

// trigger = 15 deg target - 3 deg error margin, release 2 deg lower so it doesnt flicker
// all times in 10 ms ticks: 1000 = 10 s, 180000 = 30 min, 300 = 3 s, 3 = 30 ms, 200 = 2 s
#define TRIGGER_DEG       12.0f
#define RELEASE_DEG       10.0f
#define DWELL_TICKS       1000
#define MUTE_TICKS        180000
#define CAL_SAMPLES       300
#define DEBOUNCE_TICKS    3
#define LONG_PRESS_TICKS  200

// 300 ms buzz, at most every 6 s, max 10 buzzes (3 s) per 60 s = 5% motor duty
#define PULSE_TICKS          30
#define PULSE_GAP_TICKS      600
#define BUDGET_PULSES        10
#define BUDGET_WINDOW_TICKS  6000

// set BATT_CHECK to 0 on the nucleo since it has no battery divider
// two 470k resistors halve the voltage, thresholds from power subsystem section
#define BATT_CHECK      1
#define BATT_DIVIDER    2.0f
#define BATT_WARN       3.75f
#define BATT_CUTOFF     3.65f
#define BATT_RESUME     3.85f

// last 2 KB page of 512 KB flash: 0x08000000 + 255 * 2048
// magic is just a marker so we know a real calibration was saved
#define CAL_ADDR   0x0807F800
#define CAL_PAGE   255
#define CAL_MAGIC  0xCA1B0001

typedef enum {
    CALIBRATING,
    MONITORING,
    TIMING,
    ALERTING,
    MUTED,
    LOW_BATT
} State;

typedef struct {
    float pitch;
    float roll;
} Tilt;

// saved to flash, pad makes it 32 bytes since flash writes 8 bytes at a time
typedef struct {
    uint32_t magic;
    float base_pitch, base_roll;
    float head_bias_x, head_bias_y;
    float torso_bias_x, torso_bias_y;
    uint32_t pad;
} Calib;

// running totals while calibrating
typedef struct {
    float hp, hr, tp, tr;
    float hgx, hgy, tgx, tgy;
    int count;
} CalSums;

extern ADC_HandleTypeDef hadc1;

static State state;
static Calib cal;
static CalSums sums;
static Tilt head, torso;
static int need_reset = 1;
static int low_batt_warn = 0;

// counters, all in 10 ms ticks
static uint32_t now = 0;
static uint32_t dwell = 0;
static uint32_t mute_ticks = 0;
static uint32_t motor_ticks = 0;
static uint32_t last_pulse = 0;

// start times of the last 10 buzzes, pulse_idx points at the oldest
static uint32_t pulse_times[BUDGET_PULSES];
static int pulse_idx = 0;

static void write_output(uint16_t pin, int on)
{
    // p-mosfets so low = on
    HAL_GPIO_WritePin(OUTPUT_PORT, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void motor_stop(void)
{
    motor_ticks = 0;
    write_output(MOTOR_PIN, 0);
}

static void try_pulse(void)
{
    // oldest of last 10 buzzes was under 60 s ago, out of budget
    if (now - pulse_times[pulse_idx] < BUDGET_WINDOW_TICKS)
        return;

    pulse_times[pulse_idx] = now;
    pulse_idx = (pulse_idx + 1) % BUDGET_PULSES;
    last_pulse = now;

    // motor_update turns it back off
    motor_ticks = PULSE_TICKS;
    write_output(MOTOR_PIN, 1);
}

static void motor_update(void)
{
    if (motor_ticks > 0) {
        motor_ticks--;
        if (motor_ticks == 0)
            write_output(MOTOR_PIN, 0);
    }
}

static void leds_update(void)
{
    int green = 0;
    int red = 0;
    uint32_t t;

    // blink patterns, all kept at or under 10% on time
    switch (state) {
    case CALIBRATING:
        // fast green, 20 ms every 250 ms
        green = (now % 25) < 2;
        break;
    case MONITORING:
    case TIMING:
        // 2 s cycle: double red if battery low, else 100 ms green
        t = now % 200;
        if (low_batt_warn)
            red = t < 5 || (t >= 15 && t < 20);
        else
            green = t < 10;
        break;
    case ALERTING:
        // red 100 ms every 1 s
        red = (now % 100) < 10;
        break;
    case MUTED:
        // green then red 1 s apart
        t = now % 200;
        green = t < 10;
        red = t >= 100 && t < 110;
        break;
    default:
        break;
    }

    write_output(GREEN_PIN, green);
    write_output(RED_PIN, red);
}

static void flash_save(const Calib *c)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error;
    uint64_t words[sizeof(Calib) / 8];
    uint32_t i;

    memcpy(words, c, sizeof(Calib));

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    // have to erase the page before writing
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = FLASH_BANK_1;
    erase.Page = CAL_PAGE;
    erase.NbPages = 1;
    HAL_FLASHEx_Erase(&erase, &page_error);

    // write 8 bytes at a time
    for (i = 0; i < sizeof(Calib) / 8; i++)
        HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, CAL_ADDR + i * 8, words[i]);

    HAL_FLASH_Lock();
}

static int flash_load(Calib *c)
{
    memcpy(c, (const void *)CAL_ADDR, sizeof(Calib));
    return c->magic == CAL_MAGIC;
}

static float battery_volts(void)
{
    uint32_t raw;

    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 10);
    raw = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);

    // 12 bit adc (0-4095) on 3.3 V, then undo the divider
    return raw * 3.3f / 4095.0f * BATT_DIVIDER;
}

static void accel_angles(const ImuData *d, float *pitch, float *roll)
{
    // tilt from gravity, eq 1 in design doc
    *pitch = atan2f(-d->ax, sqrtf(d->ay * d->ay + d->az * d->az)) * RAD_TO_DEG;
    *roll = atan2f(d->ay, d->az) * RAD_TO_DEG;
}

static void tilt_update(Tilt *t, const ImuData *d, float bias_x, float bias_y)
{
    float acc_pitch, acc_roll;
    float mag = sqrtf(d->ax * d->ax + d->ay * d->ay + d->az * d->az);

    // gyro step, gyro y = pitch rate and gyro x = roll rate
    t->pitch += (d->gy - bias_y) * DT;
    t->roll += (d->gx - bias_x) * DT;

    // complementary filter (eq 2), skip accel if person is moving
    if (fabsf(mag - 1.0f) <= ACCEL_GATE_G) {
        accel_angles(d, &acc_pitch, &acc_roll);
        t->pitch = ALPHA * t->pitch + (1.0f - ALPHA) * acc_pitch;
        t->roll = ALPHA * t->roll + (1.0f - ALPHA) * acc_roll;
    }
}

static void start_calibration(void)
{
    motor_stop();
    memset(&sums, 0, sizeof(sums));
    state = CALIBRATING;
}

static void start_monitoring(void)
{
    // no saved calibration yet, do one first
    if (cal.magic == CAL_MAGIC) {
        need_reset = 1;
        state = MONITORING;
    } else {
        start_calibration();
    }
}

static void add_calibration_sample(const ImuData *h, const ImuData *t)
{
    float hp, hr, tp, tr;

    accel_angles(h, &hp, &hr);
    accel_angles(t, &tp, &tr);

    sums.hp += hp;
    sums.hr += hr;
    sums.tp += tp;
    sums.tr += tr;
    sums.hgx += h->gx;
    sums.hgy += h->gy;
    sums.tgx += t->gx;
    sums.tgy += t->gy;
    sums.count++;

    if (sums.count < CAL_SAMPLES)
        return;

    // done, averages become the starting angles
    head.pitch = sums.hp / CAL_SAMPLES;
    head.roll = sums.hr / CAL_SAMPLES;
    torso.pitch = sums.tp / CAL_SAMPLES;
    torso.roll = sums.tr / CAL_SAMPLES;

    // neutral posture = head minus torso while sitting upright
    cal.magic = CAL_MAGIC;
    cal.base_pitch = head.pitch - torso.pitch;
    cal.base_roll = head.roll - torso.roll;

    // gyro should read 0 when still, so the average is the bias
    cal.head_bias_x = sums.hgx / CAL_SAMPLES;
    cal.head_bias_y = sums.hgy / CAL_SAMPLES;
    cal.torso_bias_x = sums.tgx / CAL_SAMPLES;
    cal.torso_bias_y = sums.tgy / CAL_SAMPLES;
    cal.pad = 0;
    flash_save(&cal);

    need_reset = 0;
    state = MONITORING;
}

static void update_alert_state(float s)
{
    switch (state) {
    case MONITORING:
        // past trigger, start 10 s timer
        if (s >= TRIGGER_DEG) {
            dwell = 0;
            state = TIMING;
        }
        break;
    case TIMING:
        // any sample under trigger resets, held 10 s alerts
        if (s < TRIGGER_DEG) {
            state = MONITORING;
        } else if (++dwell >= DWELL_TICKS) {
            state = ALERTING;
            try_pulse();
        }
        break;
    case ALERTING:
        // posture fixed, or still slouching so buzz again every 6 s
        if (s < RELEASE_DEG) {
            motor_stop();
            state = MONITORING;
        } else if (now - last_pulse >= PULSE_GAP_TICKS) {
            try_pulse();
        }
        break;
    case MUTED:
        if (++mute_ticks >= MUTE_TICKS)
            state = MONITORING;
        break;
    default:
        break;
    }
}

static void update_posture(void)
{
    ImuData h, t;
    float dp, dr, s;

    // skip this sample if either read fails
    if (imu_read(IMU_HEAD_ADDR, &h) != 0 || imu_read(IMU_TORSO_ADDR, &t) != 0)
        return;

    if (state == CALIBRATING) {
        add_calibration_sample(&h, &t);
        return;
    }

    // after boot or wake, start the filter at the accel angle instead of 0
    if (need_reset) {
        accel_angles(&h, &head.pitch, &head.roll);
        accel_angles(&t, &torso.pitch, &torso.roll);
        need_reset = 0;
        return;
    }

    tilt_update(&head, &h, cal.head_bias_x, cal.head_bias_y);
    tilt_update(&torso, &t, cal.torso_bias_x, cal.torso_bias_y);

    // relative angle minus baseline, strain = worse of the two axes (eq 3)
    dp = (head.pitch - torso.pitch) - cal.base_pitch;
    dr = (head.roll - torso.roll) - cal.base_roll;
    s = fmaxf(fabsf(dp), fabsf(dr));

    update_alert_state(s);
}

static void short_press(void)
{
    // unmute, or mute (also silences an active alert)
    if (state == MUTED) {
        state = MONITORING;
    } else if (state == MONITORING || state == TIMING || state == ALERTING) {
        motor_stop();
        mute_ticks = 0;
        state = MUTED;
    }
}

static void handle_button(void)
{
    static uint32_t held = 0;

    // button is active low
    int pressed = HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_RESET;

    // long press calibrates as soon as it hits 2 s
    if (pressed) {
        held++;
        if (held == LONG_PRESS_TICKS && state != LOW_BATT)
            start_calibration();
        return;
    }

    // on release, short press if it wasnt bounce or a long press
    if (held >= DEBOUNCE_TICKS && held < LONG_PRESS_TICKS)
        short_press();
    held = 0;
}

static void check_battery(void)
{
    float v = battery_volts();

    low_batt_warn = v < BATT_WARN;

    // too low, shut everything off until charged back up
    if (state != LOW_BATT && v <= BATT_CUTOFF) {
        motor_stop();
        imu_sleep(IMU_HEAD_ADDR);
        imu_sleep(IMU_TORSO_ADDR);
        state = LOW_BATT;
    } else if (state == LOW_BATT && v > BATT_RESUME) {
        imu_init(IMU_HEAD_ADDR);
        imu_init(IMU_TORSO_ADDR);
        start_monitoring();
    }
}

void app_init(void)
{
    int i;

    motor_stop();
    write_output(GREEN_PIN, 0);
    write_output(RED_PIN, 0);

    // adc self calibration, then give imus time to power up
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_Delay(50);

    // blink red until both imus respond
    while (imu_init(IMU_HEAD_ADDR) != 0 || imu_init(IMU_TORSO_ADDR) != 0) {
        write_output(RED_PIN, 1);
        HAL_Delay(500);
        write_output(RED_PIN, 0);
        HAL_Delay(500);
    }

    // pretend old buzzes were 60 s ago so the budget starts full
    for (i = 0; i < BUDGET_PULSES; i++)
        pulse_times[i] = now - BUDGET_WINDOW_TICKS;

    flash_load(&cal);
    start_monitoring();
}

void app_loop(void)
{
    static uint32_t last = 0;

    // sleep until 10 ms have passed, systick wakes us every 1 ms
    while (HAL_GetTick() - last < 10)
        __WFI();
    last = HAL_GetTick();
    now++;

    // battery at 10 Hz
    if (BATT_CHECK && now % 10 == 0)
        check_battery();

    handle_button();
    motor_update();

    // imus are asleep in low battery mode
    if (state != LOW_BATT)
        update_posture();

    leds_update();
}
