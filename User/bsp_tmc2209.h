#ifndef BSP_TMC2209_H
#define BSP_TMC2209_H

#include <stdint.h>

typedef struct {
    uint8_t  uart_ok;
    uint8_t  ifcnt;
    uint8_t  microsteps;      /* 16 if UART OK, 8 if HW fallback */
    uint8_t  version;         /* expected 0x21 */
    uint32_t gstat;
    uint32_t ioin;
    uint32_t drv_status;
    uint8_t  enabled;
} tmc2209_info_t;

void    tmc2209_init(tmc2209_info_t *info);
void    tmc2209_read_diag(tmc2209_info_t *info);
void    tmc2209_print_diag(void);
void    tmc2209_set_spreadcycle(uint8_t enable_spread);
void    tmc2209_set_vactual(int32_t vactual);
void    tmc2209_enable(uint8_t en);
uint8_t tmc2209_is_enabled(void);
uint8_t tmc2209_get_microsteps(void);

/* Motion control API */
void    tmc2209_set_target_step(int32_t step);
void    tmc2209_set_current_step(int32_t step);
int32_t tmc2209_get_current_step(void);
int32_t tmc2209_get_target_step(void);
void    tmc2209_update_200hz(void);

#endif
