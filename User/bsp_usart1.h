#ifndef BSP_USART1_H
#define BSP_USART1_H

#include <stdint.h>

void    bsp_usart1_init(uint32_t baud);
void    bsp_usart1_putc(uint8_t ch);
void    bsp_usart1_puts(const char *s);
int     bsp_usart1_getc_nonblock(void);

#endif
