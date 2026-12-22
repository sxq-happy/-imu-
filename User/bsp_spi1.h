#ifndef BSP_SPI1_H
#define BSP_SPI1_H

#include <stdint.h>

void    bsp_spi1_init(void);
void    bsp_spi1_cs_low(void);
void    bsp_spi1_cs_high(void);
uint8_t bsp_spi1_transfer(uint8_t tx);

#endif
