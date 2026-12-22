#include "stm32f10x.h"
#include "bsp_time.h"
#include "bsp_usart1.h"
#include "bsp_spi1.h"
#include "bsp_tmc2209.h"
#include "bmi270_driver.h"
#include <stdio.h>
#include <math.h>

#define RAD_TO_DEG        57.2957795f
#define MOTOR_FULL_STEPS  400.0f   /* 36HM1503A4: 0.9 deg/step = 400 full steps/rev */
#define ANGLE_DEADBAND    0.35f    /* deg: ignore tiny stationary jitter */
#define ANGLE_LIMIT_DEG   15.0f    /* +/-15 deg limit: hold at +/-15 deg if exceeded */
#define DEFAULT_RATIO     1.0f     /* 1:1 follow (board +/-15 deg -> motor +/-15 deg) */

typedef enum {
    AXIS_ROLL  = 0,
    AXIS_PITCH = 1,
    AXIS_YAW   = 2
} ctrl_axis_t;

static float       s_gx_bias  = 0.0f;
static float       s_gy_bias  = 0.0f;
static float       s_gz_bias  = 0.0f;

static float       s_roll     = 0.0f;
static float       s_pitch    = 0.0f;
static float       s_yaw      = 0.0f;
static float       s_zero_ref = 0.0f;

static ctrl_axis_t s_axis     = AXIS_ROLL;
static float       s_ratio    = DEFAULT_RATIO; /* 1:1 follow, press 'i' to invert */
static float       s_last_cmd_deg = 0.0f;
static uint8_t     s_spread   = 0U;

static float get_active_angle(void)
{
    if (s_axis == AXIS_ROLL)  return s_roll;
    if (s_axis == AXIS_PITCH) return s_pitch;
    return s_yaw;
}

static const char *get_axis_name(void)
{
    if (s_axis == AXIS_ROLL)  return "Roll";
    if (s_axis == AXIS_PITCH) return "Pitch";
    return "Yaw";
}

static void calibrate_gyro_bias(void)
{
    int i;
    float sum_x = 0.0f, sum_y = 0.0f, sum_z = 0.0f;
    bmi270_scaled_t s;

    printf("[CAL] Keep board still for 0.5s...\n");
    for (i = 0; i < 100; i++) {
        bmi270_read_scaled(&s, 0.0f, 0.0f, 0.0f);
        sum_x += s.gx_dps;
        sum_y += s.gy_dps;
        sum_z += s.gz_dps;
        delay_ms(5U);
    }
    s_gx_bias = sum_x / 100.0f;
    s_gy_bias = sum_y / 100.0f;
    s_gz_bias = sum_z / 100.0f;

    bmi270_read_scaled(&s, s_gx_bias, s_gy_bias, s_gz_bias);
    s_roll  = atan2f(s.ay_g, s.az_g) * RAD_TO_DEG;
    s_pitch = atan2f(-s.ax_g, sqrtf(s.ay_g * s.ay_g + s.az_g * s.az_g)) * RAD_TO_DEG;
    s_yaw   = 0.0f;
    s_zero_ref = get_active_angle();
    s_last_cmd_deg = 0.0f;
    tmc2209_set_current_step(0);

    printf("[CAL] Done! Gyro bias: X=%.2f Y=%.2f Z=%.2f | Zero=%s(%.2f)\n",
           s_gx_bias, s_gy_bias, s_gz_bias, get_axis_name(), s_zero_ref);
}

static void run_step_test(void)
{
    float steps_per_deg = (MOTOR_FULL_STEPS * (float)tmc2209_get_microsteps()) / 360.0f;
    int32_t q_turn = (int32_t)(90.0f * steps_per_deg);
    int i;

    printf("[TEST] STEP-pin spin: +90 -> -90 -> 0 deg...\n");
    tmc2209_enable(1U);
    tmc2209_set_current_step(0);

    tmc2209_set_target_step(q_turn);
    for (i = 0; i < 300; i++) { tmc2209_update_200hz(); delay_ms(5U); }

    tmc2209_set_target_step(-q_turn);
    for (i = 0; i < 450; i++) { tmc2209_update_200hz(); delay_ms(5U); }

    tmc2209_set_target_step(0);
    for (i = 0; i < 300; i++) { tmc2209_update_200hz(); delay_ms(5U); }

    tmc2209_print_diag();
    s_zero_ref = get_active_angle();
    s_last_cmd_deg = 0.0f;
    printf("[TEST] Done!\n");
}

/* Uses TMC2209 internal VACTUAL generator (independent of PA0 STEP pin!) */
static void run_vactual_test(void)
{
    printf("[VACTUAL] Internal TMC2209 slow spin: CW 1.5s -> CCW 1.5s...\n");
    tmc2209_enable(1U);
    tmc2209_set_vactual(15000);   /* gentle CW spin */
    delay_ms(1500U);
    tmc2209_print_diag();
    tmc2209_set_vactual(-15000);  /* gentle CCW spin */
    delay_ms(1500U);
    tmc2209_set_vactual(0);
    printf("[VACTUAL] Done!\n");
}

int main(void)
{
    uint8_t chip_id = 0U;
    uint8_t init_st = 0U;
    tmc2209_info_t tmc_info;
    int ret = 0;
    uint32_t last_sample_ms = 0U;
    uint32_t last_print_ms  = 0U;

    bsp_clock_init();
    bsp_systick_init();
    bsp_usart1_init(115200U);
    bsp_spi1_init();

    delay_ms(100U);
    printf("\n==============================================\n");
    printf(" STM32F103 + BMI270 + TMC2209 (v2 Diag+Smooth)\n");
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

    calibrate_gyro_bias();
    printf("[TIP] d=Diag  v=VACTUAL_Spin  t=STEP_Spin  m=Stealth/Spread  1/2/3=Roll/Pitch/Yaw  i=Inv  e=En  z=Zero  c=Cal\n\n");

    last_sample_ms = millis();
    last_print_ms  = millis();

    while (1) {
        uint32_t now = millis();
        int ch = bsp_usart1_getc_nonblock();

        if (ch == 'd' || ch == 'D') {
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
            printf("\n[CMD] Mode -> %s\n", s_spread ? "SpreadCycle (High Torque)" : "StealthChop2 (Silent)");
        } else if (ch == 'z' || ch == 'Z') {
            s_yaw = 0.0f;
            s_zero_ref = get_active_angle();
            s_last_cmd_deg = 0.0f;
            tmc2209_set_current_step(0);
            printf("\n[CMD] Zeroed! Axis=%s, step=0\n", get_axis_name());
        } else if (ch == 'c' || ch == 'C') {
            printf("\n");
            calibrate_gyro_bias();
        } else if (ch == '1' || ch == '2' || ch == '3') {
            s_axis = (ch == '1') ? AXIS_ROLL : ((ch == '2') ? AXIS_PITCH : AXIS_YAW);
            if (s_axis == AXIS_YAW) s_yaw = 0.0f;
            s_zero_ref = get_active_angle();
            s_last_cmd_deg = 0.0f;
            tmc2209_set_current_step(0);
            printf("\n[CMD] Axis -> %s\n", get_axis_name());
        } else if (ch == 'i' || ch == 'I') {
            s_ratio = -s_ratio;
            printf("\n[CMD] Ratio -> %.1f\n", s_ratio);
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

            acc_roll  = atan2f(s.ay_g, s.az_g) * RAD_TO_DEG;
            acc_pitch = atan2f(-s.ax_g, sqrtf(s.ay_g * s.ay_g + s.az_g * s.az_g)) * RAD_TO_DEG;

            s_roll  = 0.98f * (s_roll  + s.gx_dps * dt) + 0.02f * acc_roll;
            s_pitch = 0.98f * (s_pitch + s.gy_dps * dt) + 0.02f * acc_pitch;
            if (fabsf(s.gz_dps) > 0.15f) {
                s_yaw += s.gz_dps * dt;
            }

            /* Clamp input angle to [-15, +15] deg; hold at +/-15 deg when exceeded */
            rel_deg = get_active_angle() - s_zero_ref;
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

            tmc2209_update_200hz();

            if ((uint32_t)(now - last_print_ms) >= 50U) {
                last_print_ms = now;
                printf("Roll:%7.2f  Pitch:%7.2f  Yaw:%7.2f | Acc(g):%5.2f,%5.2f,%5.2f | Gyr:%6.1f,%6.1f,%6.1f | Step:%ld/%ld\n",
                       s_roll, s_pitch, s_yaw,
                       s.ax_g, s.ay_g, s.az_g,
                       s.gx_dps, s.gy_dps, s.gz_dps,
                       (long)tmc2209_get_current_step(),
                       (long)tmc2209_get_target_step());
            }
        }
    }
}
