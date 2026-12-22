#include "stm32f10x.h"
#include "bsp_time.h"
#include "bsp_usart1.h"
#include "bsp_spi1.h"
#include "bsp_tmc2209.h"
#include "bsp_flash.h"
#include "bmi270_driver.h"
#include <stdio.h>
#include <math.h>

#define RAD_TO_DEG        57.2957795f
#define MOTOR_FULL_STEPS  400.0f   /* 36HM1503A4: 0.9 deg/step = 400 full steps/rev */
#define ANGLE_DEADBAND    0.35f    /* deg: ignore tiny stationary jitter */
#define ANGLE_LIMIT_DEG   15.0f    /* +/-15 deg limit: hold at +/-15 deg if exceeded */
#define DEFAULT_RATIO     1.0f     /* 1:1 follow: board +/-15 deg -> motor +/-15 deg */

typedef enum {
    AXIS_ROLL  = 0,
    AXIS_PITCH = 1,
    AXIS_YAW   = 2
} ctrl_axis_t;

static float       s_gx_bias    = 0.0f;
static float       s_gy_bias    = 0.0f;
static float       s_gz_bias    = 0.0f;

static float       s_roll       = 0.0f; /* raw fused attitude */
static float       s_pitch      = 0.0f;
static float       s_yaw        = 0.0f;

static float       s_zero_roll  = 0.0f; /* calibrated 0-deg reference */
static float       s_zero_pitch = 0.0f;

static ctrl_axis_t s_axis       = AXIS_ROLL;
static float       s_ratio      = DEFAULT_RATIO;
static float       s_last_cmd_deg = 0.0f;
static uint8_t     s_spread     = 0U;
static uint8_t     s_trim_mode  = 0U; /* 1 = motor center jog mode (pause IMU follow) */

static float get_rel_roll(void)  { return s_roll  - s_zero_roll;  }
static float get_rel_pitch(void) { return s_pitch - s_zero_pitch; }

static float get_active_rel_angle(void)
{
    if (s_axis == AXIS_ROLL)  return get_rel_roll();
    if (s_axis == AXIS_PITCH) return get_rel_pitch();
    return s_yaw;
}

static const char *get_axis_name(void)
{
    if (s_axis == AXIS_ROLL)  return "Roll";
    if (s_axis == AXIS_PITCH) return "Pitch";
    return "Yaw";
}

/* Sample 100 frames (0.5s) while stationary to accurately find gyro bias & 0-deg angle */
static void calibrate_stationary_zero(uint8_t save_to_flash)
{
    int i;
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
    float sum_ax = 0.0f, sum_ay = 0.0f, sum_az = 0.0f;
    float ax, ay, az;
    bmi270_scaled_t s;

    printf("[CAL] Keep board still for 0.5s...\n");
    for (i = 0; i < 100; i++) {
        bmi270_read_scaled(&s, 0.0f, 0.0f, 0.0f);
        sum_gx += s.gx_dps;
        sum_gy += s.gy_dps;
        sum_gz += s.gz_dps;
        sum_ax += s.ax_g;
        sum_ay += s.ay_g;
        sum_az += s.az_g;
        delay_ms(5U);
    }

    s_gx_bias = sum_gx / 100.0f;
    s_gy_bias = sum_gy / 100.0f;
    s_gz_bias = sum_gz / 100.0f;

    ax = sum_ax / 100.0f;
    ay = sum_ay / 100.0f;
    az = sum_az / 100.0f;

    /*
     * PCB coordinate frame (matches silkscreen: +X right, +Y forward/green terminal, +Z up):
     *   Roll  (left/right tilt, around +Y): +gy rotates +Z toward +X -> right side down -> ax < 0
     *   Pitch (front/back tilt, around +X): +gx rotates +Y toward +Z -> nose (+Y) up   -> ay > 0
     */
    s_roll       = atan2f(-ax, az) * RAD_TO_DEG;
    s_pitch      = atan2f(ay, sqrtf(ax * ax + az * az)) * RAD_TO_DEG;
    s_yaw        = 0.0f;
    s_zero_roll  = s_roll;
    s_zero_pitch = s_pitch;
    s_last_cmd_deg = 0.0f;
    tmc2209_set_current_step(0);

    if (save_to_flash) {
        app_cal_t cal;
        cal.zero_roll   = s_zero_roll;
        cal.zero_pitch  = s_zero_pitch;
        cal.gx_bias     = s_gx_bias;
        cal.gy_bias     = s_gy_bias;
        cal.gz_bias     = s_gz_bias;
        cal.ratio       = s_ratio;
        cal.axis        = (uint8_t)s_axis;
        cal.reserved[0] = 0U;
        cal.reserved[1] = 0U;
        cal.reserved[2] = 0U;

        if (bsp_flash_save_cal(&cal) == 0) {
            printf("[CAL] Saved 0-deg to Flash! ZeroRoll=%.2f ZeroPitch=%.2f Bias=(%.2f,%.2f,%.2f)\n",
                   s_zero_roll, s_zero_pitch, s_gx_bias, s_gy_bias, s_gz_bias);
        } else {
            printf("[CAL] WARN: Flash save failed, applied in RAM only.\n");
        }
    } else {
        printf("[CAL] Zeroed in RAM! ZeroRoll=%.2f ZeroPitch=%.2f Bias=(%.2f,%.2f,%.2f)\n",
               s_zero_roll, s_zero_pitch, s_gx_bias, s_gy_bias, s_gz_bias);
    }
}

static void save_settings_to_flash(void)
{
    app_cal_t cal;
    cal.zero_roll   = s_zero_roll;
    cal.zero_pitch  = s_zero_pitch;
    cal.gx_bias     = s_gx_bias;
    cal.gy_bias     = s_gy_bias;
    cal.gz_bias     = s_gz_bias;
    cal.ratio       = s_ratio;
    cal.axis        = (uint8_t)s_axis;
    cal.reserved[0] = 0U;
    cal.reserved[1] = 0U;
    cal.reserved[2] = 0U;
    if (bsp_flash_save_cal(&cal) == 0) {
        printf("[CFG] Settings saved to Flash (Axis=%s Ratio=%.1f)\n", get_axis_name(), s_ratio);
    }
}

static void jog_motor_deg(float delta_deg)
{
    float steps_per_deg = (MOTOR_FULL_STEPS * (float)tmc2209_get_microsteps()) / 360.0f;
    int32_t delta_steps = (int32_t)(delta_deg * steps_per_deg);
    if (delta_steps == 0) {
        delta_steps = (delta_deg > 0.0f) ? 1 : -1;
    }
    s_trim_mode = 1U;
    tmc2209_enable(1U);
    tmc2209_set_target_step(tmc2209_get_target_step() + delta_steps);
    printf("\n[TRIM] Motor jog %+.1f deg (%+ld steps), target=%ld (IMU paused)\n",
           delta_deg, (long)delta_steps, (long)tmc2209_get_target_step());
}

static void run_step_test(void)
{
    float steps_per_deg = (MOTOR_FULL_STEPS * (float)tmc2209_get_microsteps()) / 360.0f;
    int32_t lim = (int32_t)(ANGLE_LIMIT_DEG * steps_per_deg);
    int i;

    printf("[TEST] STEP-pin spin: +15 -> -15 -> 0 deg...\n");
    tmc2209_enable(1U);
    tmc2209_set_current_step(0);

    tmc2209_set_target_step(lim);
    for (i = 0; i < 140; i++) { tmc2209_update_200hz(); delay_ms(5U); }

    tmc2209_set_target_step(-lim);
    for (i = 0; i < 200; i++) { tmc2209_update_200hz(); delay_ms(5U); }

    tmc2209_set_target_step(0);
    for (i = 0; i < 140; i++) { tmc2209_update_200hz(); delay_ms(5U); }

    s_last_cmd_deg = 0.0f;
    printf("[TEST] Done!\n");
}

static void run_vactual_test(void)
{
    printf("[VACTUAL] Internal TMC2209 slow spin: CW 1.5s -> CCW 1.5s...\n");
    tmc2209_enable(1U);
    tmc2209_set_vactual(15000);
    delay_ms(1500U);
    tmc2209_print_diag();
    tmc2209_set_vactual(-15000);
    delay_ms(1500U);
    tmc2209_set_vactual(0);
    printf("[VACTUAL] Done!\n");
}

int main(void)
{
    uint8_t chip_id = 0U;
    uint8_t init_st = 0U;
    tmc2209_info_t tmc_info;
    app_cal_t cal;
    bmi270_scaled_t s0;
    int ret = 0;
    uint32_t last_sample_ms = 0U;
    uint32_t last_print_ms  = 0U;

    bsp_clock_init();
    bsp_systick_init();
    bsp_usart1_init(115200U);
    bsp_spi1_init();

    delay_ms(100U);
    printf("\n==============================================\n");
    printf(" STM32F103 + BMI270 + TMC2209 (+/-15deg+Flash)\n");
    printf("==============================================\n");
    printf("[CLK] %s: SYSCLK = %lu Hz\n", g_hse_ok ? "OK (HSE 8MHz)" : "WARN (HSI)",
           (unsigned long)g_sysclk_hz);

    tmc2209_init(&tmc_info);
    tmc2209_print_diag();

    ret = bmi270_init(&chip_id, &init_st);
    if (ret != BMI270_OK) {
        printf("[IMU] ERROR ret=%d, CHIP_ID=0x%02X, STATUS=0x%02X\n", ret, chip_id, init_st);
        while (1) { delay_ms(1000U); }
    }
    printf("[IMU] OK! CHIP_ID=0x%02X, STATUS=0x%02X\n", chip_id, init_st);

    /* Load saved 0-deg calibration from Flash if present */
    if (bsp_flash_load_cal(&cal) == 0) {
        s_zero_roll  = cal.zero_roll;
        s_zero_pitch = cal.zero_pitch;
        s_gx_bias    = cal.gx_bias;
        s_gy_bias    = cal.gy_bias;
        s_gz_bias    = cal.gz_bias;
        s_ratio      = (cal.ratio == 0.0f) ? DEFAULT_RATIO : cal.ratio;
        s_axis       = (cal.axis <= 2U) ? (ctrl_axis_t)cal.axis : AXIS_ROLL;

        /* Initialize current attitude immediately from gravity (+X right, +Y forward, +Z up) */
        bmi270_read_scaled(&s0, s_gx_bias, s_gy_bias, s_gz_bias);
        s_roll  = atan2f(-s0.ax_g, s0.az_g) * RAD_TO_DEG;
        s_pitch = atan2f(s0.ay_g, sqrtf(s0.ax_g * s0.ax_g + s0.az_g * s0.az_g)) * RAD_TO_DEG;
        s_yaw   = 0.0f;
        s_last_cmd_deg = 0.0f;
        tmc2209_set_current_step(0);

        printf("[CAL] Loaded Flash 0-deg! ZeroRoll=%.2f ZeroPitch=%.2f Axis=%s Ratio=%.1f\n",
               s_zero_roll, s_zero_pitch, get_axis_name(), s_ratio);
    } else {
        printf("[CAL] No Flash calibration yet -> auto zeroing...\n");
        calibrate_stationary_zero(0U);
    }

    printf("[TIP] s=SaveZero(Flash)  z=QuickZero  c=CalRAM  1/2/3=Roll/Pitch/Yaw  i=Inv  e=En  t=Test  d=Diag\n\n");

    last_sample_ms = millis();
    last_print_ms  = millis();

    while (1) {
        uint32_t now = millis();
        int ch = bsp_usart1_getc_nonblock();

        if (ch == 's' || ch == 'S') {
            printf("\n");
            s_trim_mode = 0U;
            calibrate_stationary_zero(1U);
        } else if (ch == 'c' || ch == 'C') {
            printf("\n");
            s_trim_mode = 0U;
            calibrate_stationary_zero(0U);
        } else if (ch == 'z' || ch == 'Z') {
            s_zero_roll  = s_roll;
            s_zero_pitch = s_pitch;
            s_yaw        = 0.0f;
            s_last_cmd_deg = 0.0f;
            s_trim_mode  = 0U;
            tmc2209_set_current_step(0);
            printf("\n[CMD] Quick zeroed! Roll=0 Pitch=0 Yaw=0 Step=0\n");
        } else if (ch == '[') {
            jog_motor_deg(-5.0f);
        } else if (ch == ']') {
            jog_motor_deg(+5.0f);
        } else if (ch == '-') {
            jog_motor_deg(-1.0f);
        } else if (ch == '+') {
            jog_motor_deg(+1.0f);
        } else if (ch == '<') {
            jog_motor_deg(-0.2f);
        } else if (ch == '>') {
            jog_motor_deg(+0.2f);
        } else if (ch == '0') {
            s_trim_mode    = 0U;
            s_last_cmd_deg = 0.0f;
            tmc2209_set_current_step(0);
            printf("\n[TRIM] Motor center LOCKED as 0 deg! Resuming +/-15 deg IMU follow.\n");
        } else if (ch == 'j' || ch == 'J') {
            s_trim_mode = s_trim_mode ? 0U : 1U;
            printf("\n[TRIM] Center trim mode -> %s\n", s_trim_mode ? "ON (IMU paused)" : "OFF (IMU follow)");
        } else if (ch == 'd' || ch == 'D') {
            printf("\n");
            tmc2209_print_diag();
        } else if (ch == 'v' || ch == 'V') {
            printf("\n");
            run_vactual_test();
        } else if (ch == 't' || ch == 'T') {
            printf("\n");
            run_step_test();
        } else if (ch == 'm' || ch == 'M') {
            s_spread = s_spread ? 0U : 1U;
            tmc2209_set_spreadcycle(s_spread);
            printf("\n[CMD] Mode -> %s\n", s_spread ? "SpreadCycle" : "StealthChop2");
        } else if (ch == '1' || ch == '2' || ch == '3') {
            s_axis = (ch == '1') ? AXIS_ROLL : ((ch == '2') ? AXIS_PITCH : AXIS_YAW);
            if (s_axis == AXIS_YAW) s_yaw = 0.0f;
            s_last_cmd_deg = 0.0f;
            tmc2209_set_current_step(0);
            printf("\n[CMD] Axis -> %s\n", get_axis_name());
            save_settings_to_flash();
        } else if (ch == 'i' || ch == 'I') {
            s_ratio = -s_ratio;
            printf("\n[CMD] Direction inverted -> ratio=%.1f\n", s_ratio);
            save_settings_to_flash();
        } else if (ch == 'e' || ch == 'E') {
            tmc2209_enable(tmc2209_is_enabled() ? 0U : 1U);
            printf("\n[CMD] Motor %s\n", tmc2209_is_enabled() ? "ENABLED" : "DISABLED");
        }

        if ((uint32_t)(now - last_sample_ms) >= 5U) {
            float dt = (float)(now - last_sample_ms) * 0.001f;
            bmi270_scaled_t s;
            float acc_roll, acc_pitch, rel_deg, cmd_deg, steps_per_deg;
            uint8_t at_limit;

            last_sample_ms = now;
            bmi270_read_scaled(&s, s_gx_bias, s_gy_bias, s_gz_bias);

            /* PCB frame (+X right, +Y forward, +Z up): Roll around +Y, Pitch around +X */
            acc_roll  = atan2f(-s.ax_g, s.az_g) * RAD_TO_DEG;
            acc_pitch = atan2f(s.ay_g, sqrtf(s.ax_g * s.ax_g + s.az_g * s.az_g)) * RAD_TO_DEG;

            s_roll  = 0.98f * (s_roll  + s.gy_dps * dt) + 0.02f * acc_roll;
            s_pitch = 0.98f * (s_pitch + s.gx_dps * dt) + 0.02f * acc_pitch;
            if (fabsf(s.gz_dps) > 0.50f) {
                s_yaw += s.gz_dps * dt;
            }

            /* Only follow IMU when not in motor center-trim mode */
            if (!s_trim_mode) {
                rel_deg = get_active_rel_angle();
                at_limit = 0U;
                if (rel_deg > ANGLE_LIMIT_DEG) {
                    rel_deg  = ANGLE_LIMIT_DEG;
                    at_limit = 1U;
                } else if (rel_deg < -ANGLE_LIMIT_DEG) {
                    rel_deg  = -ANGLE_LIMIT_DEG;
                    at_limit = 1U;
                }
                cmd_deg = rel_deg * s_ratio;

                if ((fabsf(cmd_deg - s_last_cmd_deg) >= ANGLE_DEADBAND) ||
                    (at_limit && (cmd_deg != s_last_cmd_deg))) {
                    s_last_cmd_deg = cmd_deg;
                    steps_per_deg  = (MOTOR_FULL_STEPS * (float)tmc2209_get_microsteps()) / 360.0f;
                    tmc2209_set_target_step((int32_t)(cmd_deg * steps_per_deg));
                }
            }

            tmc2209_update_200hz();

            /* Print ZERO-CALIBRATED Roll/Pitch/Yaw + actual motor Step */
            if ((uint32_t)(now - last_print_ms) >= 50U) {
                last_print_ms = now;
                printf("Roll:%7.2f  Pitch:%7.2f  Yaw:%7.2f | Acc(g):%5.2f,%5.2f,%5.2f | Gyr:%6.1f,%6.1f,%6.1f | Step:%ld/%ld\n",
                       get_rel_roll(), get_rel_pitch(), s_yaw,
                       s.ax_g, s.ay_g, s.az_g,
                       s.gx_dps, s.gy_dps, s.gz_dps,
                       (long)tmc2209_get_current_step(),
                       (long)tmc2209_get_target_step());
            }
        }
    }
}
