#ifndef BSP_FLASH_H
#define BSP_FLASH_H

#include <stdint.h>

#define APP_CAL_MAGIC   0x5A362209U
#define APP_CAL_ADDR    0x0800FC00U /* STM32F103C8T6 Page 63 (last 1KB of 64KB Flash) */

typedef struct {
    uint32_t magic;
    float    zero_roll;
    float    zero_pitch;
    float    gx_bias;
    float    gy_bias;
    float    gz_bias;
    float    ratio;
    uint8_t  axis;
    uint8_t  reserved[3];
    uint32_t checksum;
} app_cal_t;

int  bsp_flash_load_cal(app_cal_t *cal);
int  bsp_flash_save_cal(const app_cal_t *cal);

#endif
