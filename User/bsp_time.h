#ifndef BSP_TIME_H
#define BSP_TIME_H

#include <stdint.h>

extern uint32_t g_sysclk_hz;
extern uint32_t g_apb2_hz;
extern uint8_t  g_hse_ok;

void     bsp_clock_init(void);
void     bsp_systick_init(void);
uint32_t millis(void);
void     delay_ms(uint32_t ms);
void     delay_us(uint32_t us);

#endif
