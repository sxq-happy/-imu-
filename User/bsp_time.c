#include "bsp_time.h"
#include "stm32f10x.h"

uint32_t g_sysclk_hz = 72000000U;
uint32_t g_apb2_hz   = 72000000U;
uint8_t  g_hse_ok    = 0U;

static volatile uint32_t s_ms_ticks = 0U;

void SysTick_Handler(void)
{
    s_ms_ticks++;
}

/*
 * Configure SYSCLK = 72MHz from 8MHz HSE crystal (X1 on PD0/PD1).
 * If HSE fails to start (e.g. cold solder on crystal), automatically fall back
 * to HSI 8MHz * 8 = 64MHz so USART1 still works and prints a clear warning.
 */
void bsp_clock_init(void)
{
    volatile uint32_t timeout = 0U;

    /* Reset RCC to HSI first */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {}

    RCC->CFGR &= ~(RCC_CFGR_SW);
    while ((RCC->CFGR & RCC_CFGR_SWS) != 0U) {}

    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON | RCC_CR_CSSON);
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U) {}

    /* Try to start 8MHz HSE */
    RCC->CR |= RCC_CR_HSEON;
    timeout = 0x20000U;
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (timeout > 0U)) {
        timeout--;
    }

    if ((RCC->CR & RCC_CR_HSERDY) != 0U) {
        /* HSE OK -> PLL = 8MHz * 9 = 72MHz */
        g_hse_ok = 1U;

        FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;

        RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2 |
                       RCC_CFGR_PLLSRC | RCC_CFGR_PLLXTPRE | RCC_CFGR_PLLMULL);
        RCC->CFGR |= RCC_CFGR_HPRE_DIV1 |
                     RCC_CFGR_PPRE2_DIV1 |
                     RCC_CFGR_PPRE1_DIV2 |
                     RCC_CFGR_PLLSRC_HSE |
                     RCC_CFGR_PLLMULL9;

        RCC->CR |= RCC_CR_PLLON;
        while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {}

        RCC->CFGR |= RCC_CFGR_SW_PLL;
        while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}

        g_sysclk_hz = 72000000U;
        g_apb2_hz   = 72000000U;
    } else {
        /* HSE failed -> fallback to HSI/2 (4MHz) * 16 = 64MHz */
        g_hse_ok = 0U;
        RCC->CR &= ~RCC_CR_HSEON;

        FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;

        RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2 |
                       RCC_CFGR_PLLSRC | RCC_CFGR_PLLXTPRE | RCC_CFGR_PLLMULL);
        RCC->CFGR |= RCC_CFGR_HPRE_DIV1 |
                     RCC_CFGR_PPRE2_DIV1 |
                     RCC_CFGR_PPRE1_DIV2 |
                     RCC_CFGR_PLLMULL16;

        RCC->CR |= RCC_CR_PLLON;
        while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {}

        RCC->CFGR |= RCC_CFGR_SW_PLL;
        while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}

        g_sysclk_hz = 64000000U;
        g_apb2_hz   = 64000000U;
    }

    SystemCoreClock = g_sysclk_hz;
}

void bsp_systick_init(void)
{
    s_ms_ticks = 0U;
    SysTick_Config(g_sysclk_hz / 1000U);
}

uint32_t millis(void)
{
    return s_ms_ticks;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = s_ms_ticks;
    while ((uint32_t)(s_ms_ticks - start) < ms) {
        __NOP();
    }
}

void delay_us(uint32_t us)
{
    uint32_t cycles = (g_sysclk_hz / 1000000U) / 5U;
    while (us--) {
        volatile uint32_t n = cycles;
        while (n--) {
            __NOP();
        }
    }
}
