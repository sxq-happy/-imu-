#ifndef BMI270_DRIVER_H
#define BMI270_DRIVER_H

#include <stdint.h>

typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} bmi270_raw_t;

typedef struct {
    float ax_g;
    float ay_g;
    float az_g;
    float gx_dps;
    float gy_dps;
    float gz_dps;
} bmi270_scaled_t;

/* Error codes */
#define BMI270_OK               0
#define BMI270_ERR_CHIP_ID     -1
#define BMI270_ERR_INIT_FAIL   -2

int     bmi270_init(uint8_t *out_chip_id, uint8_t *out_init_status);
uint8_t bmi270_read_reg(uint8_t reg);
void    bmi270_write_reg(uint8_t reg, uint8_t val);
void    bmi270_read_raw(bmi270_raw_t *raw);
void    bmi270_read_scaled(bmi270_scaled_t *out, float gx_bias, float gy_bias, float gz_bias);

#endif
