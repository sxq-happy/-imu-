#include "bsp_spi1.h"
#include "stm32f10x.h"

/*
 * SPI1 Pin Mapping (matches finalized schematic):
 *   PA4 -> IMU_CS   (Software Push-Pull Output, idle HIGH)
 *   PA5 -> IMU_SCK  (SPI1_SCK, AF Push-Pull 50MHz)
 *   PA6 -> IMU_MISO (SPI1_MISO, Floating Input)
 *   PA7 -> IMU_MOSI (SPI1_MOSI, AF Push-Pull 50MHz)
 *   PB10 -> IMU_INT1 (Input, optional)
 */
void bsp_spi1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_SPI1EN;

    /* PA4 = 0x3 (GP PP 50MHz), PA5 = 0xB (AF PP), PA6 = 0x4 (Float In), PA7 = 0xB (AF PP) */
    GPIOA->CRL &= ~(0xFFFFU << 16);
    GPIOA->CRL |=  (0xB4B3U << 16);
    GPIOA->BSRR = GPIO_BSRR_BS4; /* CS HIGH */

    /* PB10 (IMU_INT1) = Floating Input (0x4) */
    GPIOB->CRH &= ~(0x0FU << 8);
    GPIOB->CRH |=  (0x04U << 8);

    /*
     * SPI1 Mode 0 (CPOL=0, CPHA=0), Master, 8-bit, MSB first, Software NSS
     * Prescaler = 16 -> 72MHz / 16 = 4.5MHz (BMI270 max is 10MHz)
     */
    SPI1->CR1 = 0U;
    SPI1->CR1 = SPI_CR1_MSTR |
                SPI_CR1_SSM  |
                SPI_CR1_SSI  |
                SPI_CR1_BR_1 | SPI_CR1_BR_0; /* /16 */
    SPI1->CR1 |= SPI_CR1_SPE;
}

void bsp_spi1_cs_low(void)
{
    GPIOA->BSRR = GPIO_BSRR_BR4;
}

void bsp_spi1_cs_high(void)
{
    GPIOA->BSRR = GPIO_BSRR_BS4;
}

uint8_t bsp_spi1_transfer(uint8_t tx)
{
    while ((SPI1->SR & SPI_SR_TXE) == 0U) {}
    *((volatile uint8_t *)&SPI1->DR) = tx;
    while ((SPI1->SR & SPI_SR_RXNE) == 0U) {}
    return *((volatile uint8_t *)&SPI1->DR);
}
