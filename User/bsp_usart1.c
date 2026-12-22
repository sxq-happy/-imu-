#include "bsp_usart1.h"
#include "bsp_time.h"
#include "stm32f10x.h"
#include <stdio.h>

/* Retarget printf to USART1 (PA9 TX1 -> CH340N RXD, PA10 RX1 -> CH340N TXD) */
#if defined(__CC_ARM)
#pragma import(__use_no_semihosting)
struct __FILE { int handle; };
FILE __stdout;
void _sys_exit(int x) { (void)x; }
#endif

int fputc(int ch, FILE *f)
{
    (void)f;
    if (ch == '\n') {
        bsp_usart1_putc('\r');
    }
    bsp_usart1_putc((uint8_t)ch);
    return ch;
}

void bsp_usart1_init(uint32_t baud)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

    /* PA9 (TX1): AF Push-Pull 50MHz (0xB), PA10 (RX1): Floating Input (0x4) */
    GPIOA->CRH &= ~(0xFFU << 4);
    GPIOA->CRH |=  (0x4BU << 4);

    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    USART1->BRR = (uint16_t)((g_apb2_hz + (baud / 2U)) / baud);
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void bsp_usart1_putc(uint8_t ch)
{
    while ((USART1->SR & USART_SR_TXE) == 0U) {}
    USART1->DR = ch;
}

void bsp_usart1_puts(const char *s)
{
    while (*s) {
        if (*s == '\n') {
            bsp_usart1_putc('\r');
        }
        bsp_usart1_putc((uint8_t)*s++);
    }
}

int bsp_usart1_getc_nonblock(void)
{
    if ((USART1->SR & USART_SR_RXNE) != 0U) {
        return (int)(USART1->DR & 0xFFU);
    }
    return -1;
}
