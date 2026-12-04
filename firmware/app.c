#include <math.h>
#include <stdio.h>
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

// how the boards sit on the body. calibration finds "up" for each chip, so the
// only other thing we need is one chip axis that we know points forward or back:
//   collar:  flat against the chest, parts facing out. chip +z (straight out
//            of the top of the chip) points forward
//   glasses: flat against the side of the head with the cable leaving toward
//            the back, over the ear. chip +y (the connector end) points back
// the glasses rule holds on either temple and with either face against the
// head, so that board can be worn any way round as long as the cable goes back.
// +1 / -1 flips the direction. to check: lean your whole upper body forward and
// both pitch numbers on the debug uart should go positive by the same amount.
#define COLLAR_Z_FORWARD   1.0f    // +1 = +z points forward, -1 = toward the body
#define GLASSES_Y_BACK     1.0f    // +1 = +y points to the back of the head, -1 = front

// print angles on the debug uart twice a second, 0 to turn off
#define DEBUG_PRINT   1

// 100 Hz sampling, alpha = tau / (tau + dt) with tau = 2 s
// accel ignored when its length is more than 5% off from what it was at calibration
#define DT            0.01f
#define ALPHA         0.995f
#define ACCEL_GATE_G  0.05f
#define RAD_TO_DEG    57.29578f
#define DEG_TO_RAD    0.01745329f

// trigger = 15 deg target - 3 deg error margin, release 2 deg lower so it doesnt flicker
// all times in 10 ms ticks: 1000 = 10 s, 180000 = 30 min, 300 = 3 s, 3 = 30 ms, 200 = 2 s
#define TRIGGER_DEG       12.0f
#define RELEASE_DEG       10.0f
#define DWELL_TICKS       1000
#define MUTE_TICKS        180000
#define CAL_SAMPLES       300
#define DEBOUNCE_TICKS    3
#define LONG_PRESS_TICKS  200

// calibration waits 1 s after the button is let go (pressing it shakes the collar),
// then needs 3 s where neither sensor turns faster than 10 deg/s
#define CAL_SETTLE_TICKS  100
#define CAL_GYRO_LIMIT    10.0f

// the two boards never face exactly the same way: the glasses arm angles out
// from the head (about 20 deg measured on a wearer) and the head turns. so when
// comparing which way the head and the torso are tilted, directions within
// this many degrees of each other count as the same direction
#define YAW_SLACK_DEG     35.0f

// a board counts as lying flat if its normal is within ~25 deg of straight up
#define FLAT_LIMIT        0.42f

// 300 ms buzz, at most every 6 s, max 10 buzzes (3 s) per 60 s = 5% motor duty
#define PULSE_TICKS          30
#define PULSE_GAP_TICKS      600
#define BUDGET_PULSES        10
#define BUDGET_WINDOW_TICKS  6000

// calibration finished: two short buzzes, 150 ms on, 150 ms off, 150 ms on.
// the alert is one longer buzz, so the two cant be mixed up
#define DONE_BUZZ_TICKS   15
#define DONE_GAP_TICKS    15
#define DONE_TOTAL_TICKS  (2 * DONE_BUZZ_TICKS + DONE_GAP_TICKS + 1)

// set BATT_CHECK to 0 when testing without a battery
// two 470k resistors halve the voltage, thresholds from power subsystem section
#define BATT_CHECK      1
#define BATT_DIVIDER    2.0f
#define BATT_WARN       3.75f
#define BATT_CUTOFF     3.65f
#define BATT_RESUME     3.85f

// calibration lives in the last 2 KB page of flash. the chip reports its own
// flash size, so this lands on page 127 (0x0803F800) on our 256 KB RCT6 and
// page 255 on the 512 KB RET6. the linker script keeps code out of that page.
// magic is just a marker so we know a real calibration was saved
#define FLASH_KB   (*(const uint16_t *)FLASHSIZE_BASE)
#define CAL_PAGE   (FLASH_KB * 1024U / FLASH_PAGE_SIZE - 1U)
#define CAL_ADDR   (FLASH_BASE + CAL_PAGE * FLASH_PAGE_SIZE)
#define CAL_MAGIC  0xCA1B0002

typedef enum {
    CALIBRATING,
    MONITORING,
    TIMING,
    ALERTING,
    MUTED,
    LOW_BATT
} State;

typedef struct {
    float x, y, z;
} Vec3;

// what calibration learns about one sensor, saved to flash
typedef struct {
    float up[3];      // direction of "up" in the chip's own axes while sitting straight
    float accel_len;  // accel length in g while still, about 1.0
    float bias[3];    // gyro reading while still, deg/s
} SensorCal;

// pad makes it 64 bytes since flash writes 8 bytes at a time
typedef struct {
    uint32_t magic;
    SensorCal head;
    SensorCal torso;
    uint32_t pad;
} Calib;

// live state of one sensor
typedef struct {
    Vec3 up;          // where up is right now, in the chip's axes
    Vec3 up0;         // where up was at calibration
    Vec3 fwd, left;   // the wearer's forward and left directions, in the chip's axes
    float pitch;      // deg tilted forward since calibration
    float roll;       // deg tilted left since calibration
} Sensor;

// running totals while calibrating
typedef struct {
    Vec3 head_accel, head_gyro;
    Vec3 torso_accel, torso_gyro;
    int count;
} CalSums;

extern ADC_HandleTypeDef hadc1;

static State state;
static Calib cal;
static CalSums sums;
static Sensor head, torso;
static int need_reset = 1;
static int low_batt_warn = 0;
static int button_down = 0;
static float strain = 0;
static uint32_t worst_us = 0;   // longest cycle since the last debug print
static State logged_state;      // last state written to the log

static const char *state_names[] = { "CALIBRATING", "MONITORING", "TIMING", "ALERTING", "MUTED", "LOW_BATT" };

// counters, all in 10 ms ticks
static uint32_t now = 0;
static uint32_t dwell = 0;
static uint32_t mute_ticks = 0;
static uint32_t motor_ticks = 0;
static uint32_t done_ticks = 0;   // counts down through the two "calibration done" buzzes
static uint32_t last_pulse = 0;
static uint32_t cal_wait = 0;

// start times of the last 10 buzzes, pulse_idx points at the oldest
static uint32_t pulse_times[BUDGET_PULSES];
static int pulse_idx = 0;

static Vec3 v_add(Vec3 a, Vec3 b)
{
    Vec3 r = { a.x + b.x, a.y + b.y, a.z + b.z };
    return r;
}

static Vec3 v_scale(Vec3 a, float s)
{
    Vec3 r = { a.x * s, a.y * s, a.z * s };
    return r;
}

static float v_dot(Vec3 a, Vec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static Vec3 v_cross(Vec3 a, Vec3 b)
{
    Vec3 r = { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
    return r;
}

static float v_len(Vec3 a)
{
    return sqrtf(v_dot(a, a));
}

static void write_output(uint16_t pin, int on)
{
    // p-mosfets so low = on
    HAL_GPIO_WritePin(OUTPUT_PORT, pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void motor_stop(void)
{
    motor_ticks = 0;
    done_ticks = 0;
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
    uint32_t t;

    // the two "calibration done" buzzes. t counts 1, 2, 3... from the start
    if (done_ticks > 0) {
        done_ticks--;
        t = DONE_TOTAL_TICKS - done_ticks;
        write_output(MOTOR_PIN, t <= DONE_BUZZ_TICKS ||
                     (t > DONE_BUZZ_TICKS + DONE_GAP_TICKS && t <= 2 * DONE_BUZZ_TICKS + DONE_GAP_TICKS));
        return;
    }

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

// the saved baseline. printed after calibrating and again at every start-up, so
// the two can be compared to show it survived a power cycle
static void print_calibration(const char *what)
{
    printf("%s: head up %+.3f %+.3f %+.3f  gyro bias %+.2f %+.2f %+.2f\r\n", what,
           cal.head.up[0], cal.head.up[1], cal.head.up[2],
           cal.head.bias[0], cal.head.bias[1], cal.head.bias[2]);
    printf("%s: collar up %+.3f %+.3f %+.3f  gyro bias %+.2f %+.2f %+.2f\r\n", what,
           cal.torso.up[0], cal.torso.up[1], cal.torso.up[2],
           cal.torso.bias[0], cal.torso.bias[1], cal.torso.bias[2]);
}

// work out which way is forward and left for the wearer, in this chip's axes.
// up comes from calibration. toward_front is the chip axis that the mounting
// says points roughly forward. left is then the cross product of the two.
static void setup_axes(Sensor *s, const SensorCal *c, Vec3 toward_front)
{
    Vec3 up0 = { c->up[0], c->up[1], c->up[2] };
    Vec3 x = { 1, 0, 0 };
    Vec3 level;

    s->up0 = up0;

    // drop the part that points up or down, keep the level part
    level = v_add(toward_front, v_scale(up0, -v_dot(toward_front, up0)));

    if (v_len(level) < FLAT_LIMIT) {
        // that axis is pointing nearly straight up or down (collar board lying
        // flat on a desk), so it cant tell us where forward is. call chip x
        // forward so desk testing still gives sensible angles
        level = v_add(x, v_scale(up0, -v_dot(x, up0)));
        printf("note: a board is not sitting the way it is worn, forward direction is a guess\r\n");
    }

    s->fwd = v_scale(level, 1.0f / v_len(level));
    s->left = v_cross(up0, s->fwd);
}

static void setup_both_axes(void)
{
    Vec3 head_front = { 0, -GLASSES_Y_BACK, 0 };
    Vec3 torso_front = { 0, 0, COLLAR_Z_FORWARD };

    setup_axes(&head, &cal.head, head_front);
    setup_axes(&torso, &cal.torso, torso_front);
}

// start the filter at the accel direction instead of waiting for it to drift there
static int tilt_reset(Sensor *s, const ImuData *d)
{
    Vec3 a = { d->ax, d->ay, d->az };
    float len = v_len(a);

    // no gravity = sensor not giving real data yet
    if (len < 0.5f)
        return 0;

    s->up = v_scale(a, 1.0f / len);
    return 1;
}

static void tilt_update(Sensor *s, const ImuData *d, const SensorCal *c)
{
    Vec3 a = { d->ax, d->ay, d->az };
    Vec3 w = { (d->gx - c->bias[0]) * DEG_TO_RAD,
               (d->gy - c->bias[1]) * DEG_TO_RAD,
               (d->gz - c->bias[2]) * DEG_TO_RAD };
    float len = v_len(a);
    float upright;

    // gyro step. up is fixed in the room, so when the chip turns one way
    // up turns the other way in the chip's axes: d(up)/dt = up x gyro
    s->up = v_add(s->up, v_scale(v_cross(s->up, w), DT));

    // complementary filter (eq 2): pull toward the accel direction, but skip
    // it while the person is moving and accel isnt just gravity
    if (fabsf(len / c->accel_len - 1.0f) <= ACCEL_GATE_G)
        s->up = v_add(v_scale(s->up, ALPHA), v_scale(a, (1.0f - ALPHA) / len));

    s->up = v_scale(s->up, 1.0f / v_len(s->up));

    // tilt since calibration (eq 1). leaning forward tips the forward axis
    // down, so up moves toward the back of it, hence the minus signs
    upright = v_dot(s->up, s->up0);
    s->pitch = atan2f(-v_dot(s->up, s->fwd), upright) * RAD_TO_DEG;
    s->roll = atan2f(-v_dot(s->up, s->left), upright) * RAD_TO_DEG;
}

static void start_calibration(void)
{
    motor_stop();
    memset(&sums, 0, sizeof(sums));
    cal_wait = CAL_SETTLE_TICKS;
    state = CALIBRATING;
    printf("calibrating: sit up straight and hold still\r\n");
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

static int is_still(const ImuData *d)
{
    float len = sqrtf(d->ax * d->ax + d->ay * d->ay + d->az * d->az);

    return fabsf(d->gx) < CAL_GYRO_LIMIT && fabsf(d->gy) < CAL_GYRO_LIMIT &&
           fabsf(d->gz) < CAL_GYRO_LIMIT && len > 0.8f && len < 1.2f;
}

static void finish_sensor_cal(SensorCal *c, Vec3 accel_sum, Vec3 gyro_sum)
{
    Vec3 a = v_scale(accel_sum, 1.0f / CAL_SAMPLES);
    Vec3 g = v_scale(gyro_sum, 1.0f / CAL_SAMPLES);
    float len = v_len(a);

    // average accel while still is gravity, so it points straight up
    c->up[0] = a.x / len;
    c->up[1] = a.y / len;
    c->up[2] = a.z / len;
    c->accel_len = len;

    // gyro should read 0 when still, so the average is the bias
    c->bias[0] = g.x;
    c->bias[1] = g.y;
    c->bias[2] = g.z;
}

static void add_calibration_sample(const ImuData *h, const ImuData *t)
{
    Vec3 ha = { h->ax, h->ay, h->az }, hg = { h->gx, h->gy, h->gz };
    Vec3 ta = { t->ax, t->ay, t->az }, tg = { t->gx, t->gy, t->gz };

    // wait until the button has been let go for 1 s
    if (button_down) {
        cal_wait = CAL_SETTLE_TICKS;
        return;
    }
    if (cal_wait > 0) {
        cal_wait--;
        return;
    }

    // moved, start the 3 s over
    if (!is_still(h) || !is_still(t)) {
        if (sums.count > 0)
            printf("calibrating: movement, starting over\r\n");
        memset(&sums, 0, sizeof(sums));
        return;
    }

    sums.head_accel = v_add(sums.head_accel, ha);
    sums.head_gyro = v_add(sums.head_gyro, hg);
    sums.torso_accel = v_add(sums.torso_accel, ta);
    sums.torso_gyro = v_add(sums.torso_gyro, tg);
    sums.count++;

    if (sums.count < CAL_SAMPLES)
        return;

    // done. this pose is now "neutral": both sensors read 0 pitch and 0 roll here
    finish_sensor_cal(&cal.head, sums.head_accel, sums.head_gyro);
    finish_sensor_cal(&cal.torso, sums.torso_accel, sums.torso_gyro);
    cal.magic = CAL_MAGIC;
    cal.pad = 0;
    flash_save(&cal);

    setup_both_axes();
    head.up = head.up0;
    torso.up = torso.up0;
    need_reset = 0;
    state = MONITORING;

    // tell the wearer it is done without them having to look down at the led
    done_ticks = DONE_TOTAL_TICKS;

    print_calibration("new baseline");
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

// how far the head is tilted relative to the torso (eq 3). each tilt is an
// arrow: its length is how far that sensor has tipped since calibration and it
// points the way it tipped. strain is the distance between the two arrows,
// after swinging one toward the other by up to YAW_SLACK_DEG. so leaning the
// whole body gives about 0 even if the boards are not square to each other,
// and tilting only the head or only the torso gives the full angle
static float strain_angle(float head_pitch, float head_roll, float torso_pitch, float torso_roll)
{
    float h = sqrtf(head_pitch * head_pitch + head_roll * head_roll);
    float t = sqrtf(torso_pitch * torso_pitch + torso_roll * torso_roll);
    float apart;

    // angle between the two arrows, 0 to 180 deg
    apart = fabsf(atan2f(head_pitch * torso_roll - head_roll * torso_pitch,
                         head_pitch * torso_pitch + head_roll * torso_roll)) * RAD_TO_DEG;
    apart = apart > YAW_SLACK_DEG ? apart - YAW_SLACK_DEG : 0.0f;

    // third side of the triangle (law of cosines). fmaxf guards a tiny negative from rounding
    return sqrtf(fmaxf(h * h + t * t - 2.0f * h * t * cosf(apart * DEG_TO_RAD), 0.0f));
}

static void update_posture(void)
{
    ImuData h, t;

    // skip this sample if either read fails
    if (imu_read(IMU_HEAD_ADDR, &h) != 0 || imu_read(IMU_TORSO_ADDR, &t) != 0)
        return;

    if (state == CALIBRATING) {
        add_calibration_sample(&h, &t);
        return;
    }

    // after boot or wake, start the filter at the accel direction
    if (need_reset) {
        if (tilt_reset(&head, &h) && tilt_reset(&torso, &t))
            need_reset = 0;
        return;
    }

    tilt_update(&head, &h, &cal.head);
    tilt_update(&torso, &t, &cal.torso);

    // head relative to torso. no baseline to subtract, both sensors already read 0 at neutral
    strain = strain_angle(head.pitch, head.roll, torso.pitch, torso.roll);

    // bad sensor data got into the filter, throw it away and start again
    if (!isfinite(strain)) {
        need_reset = 1;
        return;
    }

    update_alert_state(strain);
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
    button_down = HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_RESET;

    // long press calibrates as soon as it hits 2 s
    if (button_down) {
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

// one line whenever the state changes, with the time, so a trial can be scored
// from the log: "TIMING -> ALERTING" is the moment the alert fired
static void log_state_change(void)
{
    if (state != logged_state)
        printf("[%7.2f s] %s -> %s\r\n", now / 100.0f, state_names[logged_state], state_names[state]);
    logged_state = state;
}

static void debug_print(void)
{
    if (state == CALIBRATING || state == LOW_BATT) {
        printf("%s\r\n", state_names[state]);
    } else {
        // pitch + = forward, roll + = left. loop = longest cycle since the last line
        printf("%-10s head %+6.1f %+6.1f  collar %+6.1f %+6.1f  strain %5.1f  loop %.2f ms\r\n",
               state_names[state], head.pitch, head.roll, torso.pitch, torso.roll, strain,
               worst_us / 1000.0f);
    }
    worst_us = 0;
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

    if (flash_load(&cal)) {
        print_calibration("saved baseline");
        setup_both_axes();
    } else {
        printf("no saved baseline, calibrating\r\n");
    }
    start_monitoring();
    logged_state = state;
}

void app_loop(void)
{
    static uint32_t last = 0;
    uint32_t us;

    // sleep until 10 ms have passed, systick wakes us every 1 ms
    while (HAL_GetTick() - last < 10)
        __WFI();

    // step by exactly 10 ms so a slow pass (like a debug print) gets made up
    // on the next one. if we fell way behind (flash erase), just start fresh
    last += 10;
    if (HAL_GetTick() - last > 50)
        last = HAL_GetTick();
    now++;

    // scope pin goes high here and low again when this cycle's work is done
    work_begin();

    // battery at 10 Hz
    if (BATT_CHECK && now % 10 == 0)
        check_battery();

    handle_button();
    motor_update();

    // imus are asleep in low battery mode
    if (state != LOW_BATT)
        update_posture();

    leds_update();

    us = work_end();
    if (us > worst_us)
        worst_us = us;

    // printing is kept outside the timed part, it is only there for debugging
    if (DEBUG_PRINT) {
        log_state_change();
        if (now % 50 == 0)
            debug_print();
    }
}
