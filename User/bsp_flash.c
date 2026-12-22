#include "bsp_flash.h"
#include "stm32f10x.h"
#include <string.h>

static uint32_t calc_checksum(const app_cal_t *cal)
{
    const uint8_t *p = (const uint8_t *)cal;
    uint32_t sum = 0x13572468U;
    uint32_t i;
    /* Hash everything except the final checksum field */
    for (i = 0U; i < (uint32_t)(sizeof(app_cal_t) - sizeof(uint32_t)); i++) {
        sum = ((sum << 5) ^ (sum >> 27)) ^ (uint32_t)p[i];
    }
    return sum;
}

int bsp_flash_load_cal(app_cal_t *cal)
{
    app_cal_t tmp;
    if (!cal) return -1;

    memcpy(&tmp, (const void *)APP_CAL_ADDR, sizeof(app_cal_t));
    if (tmp.magic != APP_CAL_MAGIC) {
        return -1;
    }
    if (tmp.checksum != calc_checksum(&tmp)) {
        return -2;
    }
    *cal = tmp;
    return 0;
}

int bsp_flash_save_cal(const app_cal_t *cal)
{
    app_cal_t buf;
    const uint16_t *src;
    volatile uint16_t *dst;
    uint32_t halfwords;
    uint32_t i;

    if (!cal) return -1;

    buf = *cal;
    buf.magic    = APP_CAL_MAGIC;
    buf.checksum = calc_checksum(&buf);

    src = (const uint16_t *)&buf;
    dst = (volatile uint16_t *)APP_CAL_ADDR;
    halfwords = (sizeof(app_cal_t) + 1U) / 2U;

    __disable_irq();

    /* Unlock Flash */
    if ((FLASH->CR & FLASH_CR_LOCK) != 0U) {
        FLASH->KEYR = 0x45670123U;
        FLASH->KEYR = 0xCDEF89ABU;
    }

    /* Clear any previous status flags */
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;

    /* Erase Page 63 (0x0800FC00) */
    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {}
    FLASH->CR |= FLASH_CR_PER;
    FLASH->AR  = APP_CAL_ADDR;
    FLASH->CR |= FLASH_CR_STRT;
    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {}
    FLASH->CR &= ~FLASH_CR_PER;

    /* Program 16-bit half-words */
    FLASH->CR |= FLASH_CR_PG;
    for (i = 0U; i < halfwords; i++) {
        dst[i] = src[i];
        while ((FLASH->SR & FLASH_SR_BSY) != 0U) {}
    }
    FLASH->CR &= ~FLASH_CR_PG;

    /* Lock Flash */
    FLASH->CR |= FLASH_CR_LOCK;

    __enable_irq();

    /* Verify write */
    return bsp_flash_load_cal(&buf);
}
