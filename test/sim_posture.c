// Laptop simulation of the posture math. Run with: make test
//
// It compiles the real firmware/app.c against fake hardware, "wears" the two
// boards the way they are worn for real (collar flat on the chest, glasses
// board flat on the side of the head), moves a simulated person around, and
// checks the firmware sees the right angles and alerts when it should.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../firmware/app.c"

#define PI 3.14159265358979

// ---- fake hardware ---------------------------------------------------------
GPIO_TypeDef fake_gpioa, fake_gpioc;
ADC_HandleTypeDef hadc1;
uint8_t fake_flash[4096];
uint16_t fake_flash_kb = 4;

static uint32_t fake_ms;
static int button_pressed;
static int motor_on, motor_starts;

void fake_wfi(void) { fake_ms++; }
void work_begin(void) { }
uint32_t work_end(void) { return 0; }
uint32_t HAL_GetTick(void) { return fake_ms; }
void HAL_Delay(uint32_t ms) { fake_ms += ms; }

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState level)
{
    (void)port;
    if (pin == GPIO_PIN_6) {
        int on = level == GPIO_PIN_RESET;
        if (on && !motor_on)
            motor_starts++;
        motor_on = on;
    }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    (void)port; (void)pin;
    return button_pressed ? GPIO_PIN_RESET : GPIO_PIN_SET;
}

int HAL_ADC_Start(ADC_HandleTypeDef *h) { (void)h; return 0; }
int HAL_ADC_PollForConversion(ADC_HandleTypeDef *h, uint32_t t) { (void)h; (void)t; return 0; }
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *h) { (void)h; return 2482; }  // 4.0 V battery
int HAL_ADC_Stop(ADC_HandleTypeDef *h) { (void)h; return 0; }
int HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h, uint32_t m) { (void)h; (void)m; return 0; }
int HAL_FLASH_Unlock(void) { return 0; }
int HAL_FLASH_Lock(void) { return 0; }

int HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *page_error)
{
    *page_error = 0xFFFFFFFF;
    memset(fake_flash + e->Page * FLASH_PAGE_SIZE, 0xFF, FLASH_PAGE_SIZE);
    return 0;
}

int HAL_FLASH_Program(uint32_t type, uintptr_t addr, uint64_t data)
{
    (void)type;
    memcpy((void *)addr, &data, 8);
    return 0;
}

// ---- simulated person ------------------------------------------------------
// body axes: x = forward, y = left, z = up. pitch + = lean forward, roll + = lean left
typedef struct { double m[3][3]; } Mat;   // columns = where the axes point

typedef struct {
    Mat mount;                 // chip axes written in body axes
    double pitch, roll;        // where this body part is now, deg
    double yaw;                // turned left about its own long axis, deg (head only)
    double prev_pitch, prev_roll, prev_yaw;
    double gyro_bias[3];
    double accel_offset[3];
} Part;

static Part sim_head, sim_torso;
static double wiggle_dps;      // extra shaking added to the collar gyro
static double head_yaw_goal;   // pose() turns the head to this, deg, + = left

static double noise(void)
{
    static uint32_t seed = 12345;
    seed = seed * 1664525u + 1013904223u;
    return ((seed >> 8) / 8388608.0) - 1.0;   // -1..1
}

// tilt first, then turn about the body part's own long axis. so a head turn on
// a leaning body turns about the leaning spine, not about straight up
static Mat body_to_world(double pitch_deg, double roll_deg, double yaw_deg)
{
    double p = pitch_deg * PI / 180, r = -roll_deg * PI / 180, y = yaw_deg * PI / 180;
    double cp = cos(p), sp = sin(p), cr = cos(r), sr = sin(r), cy = cos(y), sy = sin(y);
    // Ry(pitch) * Rx(-roll)
    Mat tilt = {{ { cp, sp * sr, sp * cr }, { 0, cr, -sr }, { -sp, cp * sr, cp * cr } }};
    Mat turn = {{ { cy, -sy, 0 }, { sy, cy, 0 }, { 0, 0, 1 } }};
    Mat m;
    int i, j, k;

    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) {
            m.m[i][j] = 0;
            for (k = 0; k < 3; k++)
                m.m[i][j] += tilt.m[i][k] * turn.m[k][j];
        }
    return m;
}

static void mat_t_vec(const Mat *m, const double v[3], double out[3])
{
    int i;
    for (i = 0; i < 3; i++)
        out[i] = m->m[0][i] * v[0] + m->m[1][i] * v[1] + m->m[2][i] * v[2];
}

// build a mount from where chip z points, then spin the chip in its own plane
static Mat make_mount(double zx, double zy, double zz, double spin_deg)
{
    double len = sqrt(zx * zx + zy * zy + zz * zz);
    double z[3] = { zx / len, zy / len, zz / len };
    double ref[3] = { 0, 0, 1 };
    double x0[3], y0[3], x[3], y[3];
    double a = spin_deg * PI / 180, d, n;
    Mat m;
    int i;

    // x0 = part of "up" that is in the board's plane
    d = ref[0] * z[0] + ref[1] * z[1] + ref[2] * z[2];
    for (i = 0; i < 3; i++) x0[i] = ref[i] - d * z[i];
    n = sqrt(x0[0] * x0[0] + x0[1] * x0[1] + x0[2] * x0[2]);
    for (i = 0; i < 3; i++) x0[i] /= n;
    y0[0] = z[1] * x0[2] - z[2] * x0[1];
    y0[1] = z[2] * x0[0] - z[0] * x0[2];
    y0[2] = z[0] * x0[1] - z[1] * x0[0];
    for (i = 0; i < 3; i++) x[i] = cos(a) * x0[i] + sin(a) * y0[i];
    y[0] = z[1] * x[2] - z[2] * x[1];
    y[1] = z[2] * x[0] - z[0] * x[2];
    y[2] = z[0] * x[1] - z[1] * x[0];
    for (i = 0; i < 3; i++) { m.m[i][0] = x[i]; m.m[i][1] = y[i]; m.m[i][2] = z[i]; }
    return m;
}

static void part_read(Part *p, ImuData *d, double extra_gyro)
{
    Mat now_r = body_to_world(p->pitch, p->roll, p->yaw);
    Mat old_r = body_to_world(p->prev_pitch, p->prev_roll, p->prev_yaw);
    double world_up[3] = { 0, 0, 1 };
    double up_body[3], up_chip[3], w_body[3], w_chip[3];
    double rel[3][3];
    int i, j, k;

    // accel at rest reads 1 g straight up
    mat_t_vec(&now_r, world_up, up_body);
    mat_t_vec(&p->mount, up_body, up_chip);

    // turn rate from how the body moved over the last 10 ms: old^T * new = I + [w dt]x
    for (i = 0; i < 3; i++)
        for (j = 0; j < 3; j++) {
            rel[i][j] = 0;
            for (k = 0; k < 3; k++)
                rel[i][j] += old_r.m[k][i] * now_r.m[k][j];
        }
    w_body[0] = (rel[2][1] - rel[1][2]) / 2 / 0.01;
    w_body[1] = (rel[0][2] - rel[2][0]) / 2 / 0.01;
    w_body[2] = (rel[1][0] - rel[0][1]) / 2 / 0.01;
    mat_t_vec(&p->mount, w_body, w_chip);

    d->ax = up_chip[0] + p->accel_offset[0] + 0.002 * noise();
    d->ay = up_chip[1] + p->accel_offset[1] + 0.002 * noise();
    d->az = up_chip[2] + p->accel_offset[2] + 0.002 * noise();
    d->gx = w_chip[0] * 180 / PI + p->gyro_bias[0] + 0.1 * noise() + extra_gyro * noise();
    d->gy = w_chip[1] * 180 / PI + p->gyro_bias[1] + 0.1 * noise() + extra_gyro * noise();
    d->gz = w_chip[2] * 180 / PI + p->gyro_bias[2] + 0.1 * noise() + extra_gyro * noise();

    p->prev_pitch = p->pitch;
    p->prev_roll = p->roll;
    p->prev_yaw = p->yaw;
}

int imu_init(uint8_t addr) { (void)addr; return 0; }
void imu_sleep(uint8_t addr) { (void)addr; }

int imu_read(uint8_t addr, ImuData *d)
{
    if (addr == IMU_HEAD_ADDR)
        part_read(&sim_head, d, 0);
    else
        part_read(&sim_torso, d, wiggle_dps);
    return 0;
}

// ---- test helpers ----------------------------------------------------------
static int failures;
static float max_strain;

static void check(int ok, const char *what)
{
    printf("  %s  %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok)
        failures++;
}

// move to a pose over move_s seconds, then hold for hold_s seconds
static void pose(double hp, double hr, double tp, double tr, double move_s, double hold_s)
{
    double hp0 = sim_head.pitch, hr0 = sim_head.roll, tp0 = sim_torso.pitch, tr0 = sim_torso.roll;
    double hy0 = sim_head.yaw;
    int steps = (int)(move_s * 100), i;

    for (i = 1; i <= steps; i++) {
        double f = (double)i / steps;
        sim_head.pitch = hp0 + (hp - hp0) * f;
        sim_head.roll = hr0 + (hr - hr0) * f;
        sim_head.yaw = hy0 + (head_yaw_goal - hy0) * f;
        sim_torso.pitch = tp0 + (tp - tp0) * f;
        sim_torso.roll = tr0 + (tr - tr0) * f;
        app_loop();
    }
    max_strain = 0;
    for (i = 0; i < (int)(hold_s * 100); i++) {
        app_loop();
        if (strain > max_strain)
            max_strain = strain;
    }
}

static int near(float got, float want, float tol)
{
    return fabsf(got - want) <= tol;
}

// slack = extra deg allowed where a crooked mount leaks one axis into the other
static void run(const char *title, Mat head_mount, Mat torso_mount, float slack)
{
    int starts;

    printf("\n%s\n", title);
    memset(fake_flash, 0xFF, sizeof(fake_flash));
    memset(&sim_head, 0, sizeof(sim_head));
    memset(&sim_torso, 0, sizeof(sim_torso));
    sim_head.mount = head_mount;
    sim_torso.mount = torso_mount;
    sim_head.gyro_bias[0] = 1.0;  sim_head.gyro_bias[1] = -0.7; sim_head.gyro_bias[2] = 0.4;
    sim_torso.gyro_bias[0] = -0.5; sim_torso.gyro_bias[1] = 0.9; sim_torso.gyro_bias[2] = -1.1;
    sim_head.accel_offset[0] = 0.02; sim_head.accel_offset[1] = -0.015;
    sim_torso.accel_offset[1] = 0.02; sim_torso.accel_offset[2] = -0.02;
    button_pressed = 0;
    wiggle_dps = 0;
    head_yaw_goal = 0;
    motor_on = 0;
    memset(&cal, 0, sizeof(cal));

    // first boot, nothing saved: calibrates on its own after 1 s settle + 3 s
    starts = motor_starts;
    app_init();
    check(state == CALIBRATING, "first boot goes into calibration");
    pose(0, 0, 0, 0, 0, 3.9);
    check(state == CALIBRATING, "still calibrating at 3.9 s");
    pose(0, 0, 0, 0, 0, 0.3);
    check(state == MONITORING, "calibration done by 4.2 s");
    pose(0, 0, 0, 0, 0, 2);
    check(motor_starts == starts + 2 && !motor_on, "calibration done: two short buzzes, then motor off");
    check(max_strain < 1.0f, "sitting straight reads under 1 deg");

    // quick nod: 20 deg in 0.2 s. only the gyro is fast enough to follow this,
    // so it fails if the gyro direction is wrong
    pose(20, 0, 0, 0, 0.2, 0);
    check(near(head.pitch, 20, 1.5f), "fast 20 deg nod tracked right away (gyro direction)");
    pose(20, 0, 0, 0, 0, 5);
    printf("        head forward 20 -> pitch %+.1f roll %+.1f\n", head.pitch, head.roll);
    check(near(head.pitch, 20, 1.0f) && near(head.roll, 0, 1.0f + slack), "head forward 20: pitch +20, roll 0");
    check(near(strain, 20, 1.0f), "head forward 20: strain 20");
    check(state == TIMING, "past 12 deg starts the 10 s timer");
    starts = motor_starts;
    pose(20, 0, 0, 0, 0, 5.5);
    check(state == ALERTING && motor_starts == starts + 1, "held 10 s: alert and one buzz");
    pose(0, 0, 0, 0, 0.5, 2);
    check(state == MONITORING && max_strain < 12, "sitting back up clears the alert");

    // whole upper body leans, head stays in line with it: not neck strain
    pose(25, 0, 25, 0, 0.5, 3);
    check(near(torso.pitch, 25, 1.0f), "leaning forward 25: collar pitch +25");
    printf("        leaning forward 25 together -> worst strain %.1f\n", max_strain);
    check(max_strain < 3.0f, "leaning forward together: strain stays near 0");
    pose(-15, 0, -15, 0, 0.5, 3);
    check(max_strain < 3.0f, "leaning back together: strain stays near 0");
    pose(0, 0, 0, 0, 0.5, 1);

    // looking left and right with the head level: not neck strain
    head_yaw_goal = 30;
    pose(0, 0, 0, 0, 0.4, 12);
    check(max_strain < 2.0f, "head turned 30 left for 12 s: strain stays near 0");
    head_yaw_goal = -30;
    pose(0, 0, 0, 0, 0.6, 12);
    check(max_strain < 2.0f, "head turned 30 right for 12 s: strain stays near 0");
    head_yaw_goal = 70;
    pose(0, 0, 0, 0, 0.6, 3);
    check(max_strain < 2.0f, "head turned 70 left: strain stays near 0");

    // same turn while the whole upper body is leaning back in the chair
    pose(-20, 0, -20, 0, 0.6, 3);
    printf("        leaning back 20, head turned 70 -> worst strain %.1f\n", max_strain);
    head_yaw_goal = 30;
    pose(-20, 0, -20, 0, 0.6, 3);
    printf("        leaning back 20, head turned 30 -> worst strain %.1f\n", max_strain);
    head_yaw_goal = 0;
    pose(0, 0, 0, 0, 0.5, 1);

    // sideways
    pose(0, 15, 0, 0, 0.3, 4);
    printf("        head left 15 -> pitch %+.1f roll %+.1f\n", head.pitch, head.roll);
    check(near(head.roll, 15, 1.0f) && near(head.pitch, 0, 1.0f + slack), "head tilted left 15: roll +15, pitch 0");
    check(near(strain, 15, 1.0f), "head tilted left 15: strain 15");
    pose(0, -15, 0, 0, 0.3, 4);
    check(near(head.roll, -15, 1.0f), "head tilted right 15: roll -15");
    pose(0, 12, 0, 12, 0.3, 3);
    check(max_strain < 3.0f, "leaning left together: strain stays near 0");

    // head forward on a leaning body
    pose(35, 0, 15, 0, 0.5, 4);
    // pitch and roll are worked out separately, so on a crooked mount a big
    // tilt like this reads a little high once they are combined
    check(near(strain, 20, 1.5f + slack / 4), "head +35 on torso +15: strain 20");

    // slouch: torso back, head forward. the two tilts add up
    pose(8, 0, -8, 0, 0.5, 4);
    printf("        head +8 on torso -8 -> strain %.1f\n", strain);
    check(strain >= 13.5f && strain <= 17.0f, "head +8 on torso -8: strain about 16");
    pose(0, 0, 15, 0, 0.5, 4);
    check(near(strain, 15, 1.0f), "torso forward 15, head level: strain 15");
    pose(0, 0, 0, 0, 0.5, 2);

    // recalibrate with a long press while slouched 10 deg, shaking the collar
    sim_head.pitch = sim_head.prev_pitch = 10;
    button_pressed = 1;
    wiggle_dps = 40;
    pose(10, 0, 0, 0, 0, 2.5);
    check(state == CALIBRATING, "2 s long press starts calibration");
    button_pressed = 0;
    pose(10, 0, 0, 0, 0, 3);
    check(state == CALIBRATING && sums.count == 0, "no samples taken while the collar is shaking");
    wiggle_dps = 0;
    starts = motor_starts;
    pose(10, 0, 0, 0, 0, 3.2);
    check(state == MONITORING, "finishes 3 s after it goes still");
    pose(10, 0, 0, 0, 0, 2);
    check(max_strain < 1.0f, "new neutral pose reads under 1 deg");
    check(motor_starts == starts + 2 && !motor_on, "recalibration done: two short buzzes, then motor off");
    pose(25, 0, 0, 0, 0.3, 3);
    check(near(strain, 15, 1.0f), "15 deg past the new neutral: strain 15");

    // power cycle: calibration comes back from flash
    pose(10, 0, 0, 0, 0.3, 1);
    memset(&cal, 0, sizeof(cal));
    app_init();
    check(state == MONITORING, "after power cycle: calibration loaded from flash");
    pose(25, 0, 0, 0, 0.3, 3);
    check(near(strain, 15, 1.0f), "after power cycle: still reads 15");
}

int main(void)
{
    // glasses mounts all have chip y (the connector end) pointing back, which is
    // what the firmware relies on. spin 0 with z to the right and spin 180 with
    // z to the left are the two ways round that does that.
    // collar: chip z forward, chip spun any amount in its plane
    run("right temple, parts facing out", make_mount(0, -1, 0, 0), make_mount(1, 0, 0, 0), 0);
    run("left temple, parts facing out (board upside down), collar chip spun 215 deg",
        make_mount(0, 1, 0, 180), make_mount(1, 0, 0, 215), 0);
    run("collar leaning back 25 deg on the chest, glasses arm sloping 12 deg and tilted 7 deg",
        make_mount(0, -1, 0.12, 12), make_mount(cos(25 * PI / 180), 0, sin(25 * PI / 180), -40), 0);

    // boards not square to the body: glasses arm splayed 5 deg, collar clipped
    // 10 deg off centre. forward lean leaks into sideways and the other way round
    run("crooked: glasses arm splayed 5 deg and sloping 8 deg, collar 10 deg off centre",
        make_mount(-0.087, 1, 0, 172), make_mount(cos(10 * PI / 180), sin(10 * PI / 180), 0, -40), 4.0f);

    // what the worn recording showed: glasses arm angled 20 deg out from the head
    run("glasses arm angled out 20 deg (as measured on a wearer)",
        make_mount(-0.342, 1, 0, 180), make_mount(1, 0, 0, 0), 8.0f);

    printf("\n%s (%d failed)\n", failures ? "SOME CHECKS FAILED" : "all checks passed", failures);
    return failures != 0;
}
