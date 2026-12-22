#include "bsp_tmc2209.h"
#include "bsp_time.h"
#include "stm32f10x.h"
#include <stdio.h>
#include <math.h>

/*
 * TMC2209 Pin Mapping (matches finalized schematic):
 *   PA0 -> TMC_STEP    (Push-Pull Output, pulsed in TIM3 20kHz ISR)
 *   PA1 -> TMC_DIR     (Push-Pull Output)
 *   PA2 -> TMC_UART_TX (USART2_TX -> 1k -> PDN_UART)
 *   PA3 -> TMC_UART_RX (USART2_RX -> PDN_UART)
 *   PB0 -> TMC_ENN     (Push-Pull Output, Active LOW: 0=Enable, 1=Disable)
 *   PB1 -> TMC_DIAG    (Input, StallGuard / Fault)
 */

#define TMC_SLAVE_ADDR      0x00U
#define TMC_REG_GCONF       0x00U
#define TMC_REG_GSTAT       0x01U
#define TMC_REG_IFCNT       0x02U
#define TMC_REG_IOIN        0x06U
#define TMC_REG_IHOLD_IRUN  0x10U
#define TMC_REG_TPOWERDOWN  0x11U
#define TMC_REG_VACTUAL     0x22U
#define TMC_REG_CHOPCONF    0x6CU
#define TMC_REG_DRV_STATUS  0x6FU

#define STEP_ISR_HZ         20000U

static volatile int32_t  s_cur_step    = 0;
static volatile int32_t  s_tgt_step    = 0;
static volatile int32_t  s_vel_sps     = 0;
static volatile uint32_t s_phase_acc   = 0U;
static volatile uint8_t  s_enabled     = 0U;
static uint8_t           s_microsteps  = 8U;
static uint8_t           s_spread_mode = 0U;
static float             s_vel_f       = 0.0f;

static uint8_t tmc_crc8(const uint8_t *datagram, uint8_t len)
{
    uint8_t crc = 0U;
    uint8_t i, j;
    for (i = 0U; i < len; i++) {
        uint8_t b = datagram[i];
        for (j = 0U; j < 8U; j++) {
            if (((crc >> 7) ^ (b & 0x01U)) != 0U) {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            } else {
                crc = (uint8_t)(crc << 1);
            }
            b >>= 1;
        }
    }
    return crc;
}

static void usart2_init(uint32_t baud)
{
    uint32_t pclk1 = g_sysclk_hz / 2U;

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    /* PA2 (TX2) = AF PP 50MHz (0xB), PA3 (RX2) = Floating Input (0x4) */
    GPIOA->CRL &= ~(0xFFU << 8);
    GPIOA->CRL |=  (0x4BU << 8);

    USART2->CR1 = 0U;
    USART2->CR2 = 0U;
    USART2->CR3 = 0U;
    USART2->BRR = (uint16_t)((pclk1 + (baud / 2U)) / baud);
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void usart2_flush_rx(void)
{
    while ((USART2->SR & USART_SR_RXNE) != 0U) {
        (void)USART2->DR;
    }
}

static void usart2_send_bytes(const uint8_t *buf, uint8_t len)
{
    uint8_t i;
    for (i = 0U; i < len; i++) {
        while ((USART2->SR & USART_SR_TXE) == 0U) {}
        USART2->DR = buf[i];
    }
    while ((USART2->SR & USART_SR_TC) == 0U) {}
}

static int usart2_recv_byte_timeout(uint8_t *out, uint32_t timeout_ms)
{
    uint32_t t0 = millis();
    while ((USART2->SR & USART_SR_RXNE) == 0U) {
        if ((uint32_t)(millis() - t0) >= timeout_ms) {
            return -1;
        }
    }
    *out = (uint8_t)(USART2->DR & 0xFFU);
    return 0;
}

static void tmc_uart_write_reg(uint8_t reg, uint32_t val)
{
    uint8_t tx[8];
    tx[0] = 0x05U;
    tx[1] = TMC_SLAVE_ADDR;
    tx[2] = reg | 0x80U;
    tx[3] = (uint8_t)((val >> 24) & 0xFFU);
    tx[4] = (uint8_t)((val >> 16) & 0xFFU);
    tx[5] = (uint8_t)((val >> 8)  & 0xFFU);
    tx[6] = (uint8_t)(val & 0xFFU);
    tx[7] = tmc_crc8(tx, 7U);

    usart2_flush_rx();
    usart2_send_bytes(tx, 8U);
    delay_ms(2U);
    usart2_flush_rx();
}

static int tmc_uart_read_reg(uint8_t reg, uint32_t *out_val)
{
    uint8_t tx[4];
    uint8_t rx[14];
    uint8_t i;
    uint8_t got = 0U;

    tx[0] = 0x05U;
    tx[1] = TMC_SLAVE_ADDR;
    tx[2] = reg & 0x7FU;
    tx[3] = tmc_crc8(tx, 3U);

    usart2_flush_rx();
    usart2_send_bytes(tx, 4U);

    for (i = 0U; i < 14U; i++) {
        if (usart2_recv_byte_timeout(&rx[i], 10U) != 0) {
            break;
        }
        got++;
    }

    if (got >= 8U) {
        for (i = 0U; i <= (uint8_t)(got - 8U); i++) {
            if (rx[i] == 0x05U && rx[i + 1U] == 0xFFU && rx[i + 2U] == (reg & 0x7FU)) {
                if (tmc_crc8(&rx[i], 7U) == rx[i + 7U]) {
                    *out_val = ((uint32_t)rx[i + 3U] << 24) |
                               ((uint32_t)rx[i + 4U] << 16) |
                               ((uint32_t)rx[i + 5U] << 8)  |
                               ((uint32_t)rx[i + 6U]);
                    return 0;
                }
            }
        }
    }
    return -1;
}

static void tim3_step_timer_init(void)
{
    uint32_t tim_clk = g_sysclk_hz;
    uint32_t psc     = (tim_clk / 1000000U) - 1U;
    uint32_t arr     = (1000000U / STEP_ISR_HZ) - 1U;

    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    TIM3->CR1  = 0U;
    TIM3->PSC  = (uint16_t)psc;
    TIM3->ARR  = (uint16_t)arr;
    TIM3->CNT  = 0U;
    TIM3->DIER = TIM_DIER_UIE;
    TIM3->SR   = 0U;

    NVIC_SetPriority(TIM3_IRQn, 1U);
    NVIC_EnableIRQ(TIM3_IRQn);
    TIM3->CR1 |= TIM_CR1_CEN;
}

void TIM3_IRQHandler(void)
{
    int32_t vel;
    uint32_t abs_vel;

    if ((TIM3->SR & TIM_SR_UIF) == 0U) {
        return;
    }
    TIM3->SR = ~TIM_SR_UIF;

    if (!s_enabled) {
        s_phase_acc = 0U;
        return;
    }

    vel = s_vel_sps;
    if (vel == 0 || s_cur_step == s_tgt_step) {
        s_phase_acc = 0U;
        return;
    }

    if (vel > 0) {
        GPIOA->BSRR = GPIO_BSRR_BS1; /* DIR = HIGH */
        abs_vel = (uint32_t)vel;
    } else {
        GPIOA->BSRR = GPIO_BSRR_BR1; /* DIR = LOW */
        abs_vel = (uint32_t)(-vel);
    }

    s_phase_acc += abs_vel;
    if (s_phase_acc >= STEP_ISR_HZ) {
        s_phase_acc -= STEP_ISR_HZ;

        if ((vel > 0 && s_cur_step < s_tgt_step) ||
            (vel < 0 && s_cur_step > s_tgt_step)) {
            volatile uint8_t d;
            GPIOA->BSRR = GPIO_BSRR_BS0; /* STEP HIGH (~4us pulse) */
            for (d = 0U; d < 48U; d++) { __NOP(); }
            GPIOA->BSRR = GPIO_BSRR_BR0; /* STEP LOW */

            if (vel > 0) {
                s_cur_step++;
            } else {
                s_cur_step--;
            }
        }
    }
}

void tmc2209_read_diag(tmc2209_info_t *info)
{
    uint32_t v = 0U;
    if (!info) return;

    info->uart_ok    = 0U;
    info->ifcnt      = 0U;
    info->version    = 0U;
    info->gstat      = 0U;
    info->ioin       = 0U;
    info->drv_status = 0U;
    info->microsteps = s_microsteps;
    info->enabled    = s_enabled;

    if (tmc_uart_read_reg(TMC_REG_IOIN, &v) == 0) {
        info->uart_ok = 1U;
        info->ioin    = v;
        info->version = (uint8_t)((v >> 24) & 0xFFU);
    }
    if (tmc_uart_read_reg(TMC_REG_IFCNT, &v) == 0) {
        info->ifcnt = (uint8_t)(v & 0xFFU);
    }
    if (tmc_uart_read_reg(TMC_REG_GSTAT, &v) == 0) {
        info->gstat = v;
    }
    if (tmc_uart_read_reg(TMC_REG_DRV_STATUS, &v) == 0) {
        info->drv_status = v;
    }
}

void tmc2209_print_diag(void)
{
    tmc2209_info_t d;
    tmc2209_read_diag(&d);
    if (!d.uart_ok) {
        printf("[TMC-DIAG] UART NO REPLY (check PA2/PA3, R6 1k, TMC2209 power/solder)\n");
        return;
    }
    printf("[TMC-DIAG] VER=0x%02X IFCNT=%u IOIN=0x%08lX (ENN=%u STEP=%u DIR=%u)\n",
           d.version, d.ifcnt, (unsigned long)d.ioin,
           (unsigned)((d.ioin >> 0) & 1U),
           (unsigned)((d.ioin >> 7) & 1U),
           (unsigned)((d.ioin >> 9) & 1U));
    printf("[TMC-DIAG] GSTAT=0x%02lX (reset=%u drv_err=%u uv_cp=%u)\n",
           (unsigned long)(d.gstat & 0xFFU),
           (unsigned)((d.gstat >> 0) & 1U),
           (unsigned)((d.gstat >> 1) & 1U),
           (unsigned)((d.gstat >> 2) & 1U));
    printf("[TMC-DIAG] DRV=0x%08lX (OLA=%u OLB=%u S2GA=%u S2GB=%u OT=%u CS=%u STEALTH=%u STST=%u)\n",
           (unsigned long)d.drv_status,
           (unsigned)((d.drv_status >> 28) & 1U),
           (unsigned)((d.drv_status >> 29) & 1U),
           (unsigned)((d.drv_status >> 24) & 1U),
           (unsigned)((d.drv_status >> 25) & 1U),
           (unsigned)((d.drv_status >> 1)  & 1U),
           (unsigned)((d.drv_status >> 16) & 0x1FU),
           (unsigned)((d.drv_status >> 30) & 1U),
           (unsigned)((d.drv_status >> 31) & 1U));
}

void tmc2209_set_spreadcycle(uint8_t enable_spread)
{
    uint32_t gconf = 0x000001C0U; /* multistep_filt=1, mstep_reg_select=1, pdn_disable=1 */
    s_spread_mode = enable_spread ? 1U : 0U;
    if (s_spread_mode) {
        gconf |= (1U << 2); /* en_SpreadCycle=1 */
    }
    tmc_uart_write_reg(TMC_REG_GCONF, gconf);
}

void tmc2209_set_vactual(int32_t vactual)
{
    tmc_uart_write_reg(TMC_REG_VACTUAL, (uint32_t)vactual & 0x00FFFFFFU);
}

void tmc2209_init(tmc2209_info_t *info)
{
    uint32_t ifcnt_before = 0U, ifcnt_after = 0U;
    int rd_ok;

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;

    GPIOA->CRL &= ~(0xFFU);
    GPIOA->CRL |=  (0x33U);
    GPIOA->BSRR = GPIO_BSRR_BR0 | GPIO_BSRR_BR1;

    GPIOB->CRL &= ~(0xFFU);
    GPIOB->CRL |=  (0x43U);
    GPIOB->BSRR = GPIO_BSRR_BS0;
    s_enabled = 0U;

    usart2_init(115200U);
    delay_ms(10U);

    rd_ok = tmc_uart_read_reg(TMC_REG_IFCNT, &ifcnt_before);
    if (rd_ok == 0) {
        /* Clear GSTAT flags */
        tmc_uart_write_reg(TMC_REG_GSTAT, 0x07U);

        /* GCONF: StealthChop2 silent + multistep_filt + MRES select + UART */
        tmc2209_set_spreadcycle(0U);

        /* CHOPCONF: intpol=1, MRES=4 (16 microsteps), vsense=1, TBL=2, HSTRT=5, TOFF=3 */
        tmc_uart_write_reg(TMC_REG_CHOPCONF, 0x14030053U);

        /* IRUN=21 (~0.36A), IHOLD=8 (~0.15A), IHOLDDELAY=6 */
        tmc_uart_write_reg(TMC_REG_IHOLD_IRUN, (6U << 16) | (21U << 8) | 8U);
        tmc_uart_write_reg(TMC_REG_TPOWERDOWN, 20U);
        tmc_uart_write_reg(TMC_REG_VACTUAL, 0U);

        (void)tmc_uart_read_reg(TMC_REG_IFCNT, &ifcnt_after);
        if ((uint8_t)(ifcnt_after & 0xFFU) != (uint8_t)(ifcnt_before & 0xFFU)) {
            s_microsteps = 16U;
        } else {
            s_microsteps = 8U;
        }
    } else {
        s_microsteps = 8U;
    }

    tim3_step_timer_init();
    tmc2209_enable(1U);
    delay_ms(5U);

    if (info) {
        tmc2209_read_diag(info);
    }
}

void tmc2209_enable(uint8_t en)
{
    if (en) {
        s_enabled = 1U;
        GPIOB->BSRR = GPIO_BSRR_BR0;
    } else {
        s_enabled = 0U;
        s_vel_f = 0.0f;
        s_vel_sps = 0;
        GPIOB->BSRR = GPIO_BSRR_BS0;
    }
}

uint8_t tmc2209_is_enabled(void) { return s_enabled; }
uint8_t tmc2209_get_microsteps(void) { return s_microsteps; }
void    tmc2209_set_target_step(int32_t step) { s_tgt_step = step; }
int32_t tmc2209_get_current_step(void) { return s_cur_step; }
int32_t tmc2209_get_target_step(void) { return s_tgt_step; }

void tmc2209_set_current_step(int32_t step)
{
    __disable_irq();
    s_cur_step  = step;
    s_tgt_step  = step;
    s_vel_sps   = 0;
    s_vel_f     = 0.0f;
    s_phase_acc = 0U;
    __enable_irq();
}

void tmc2209_update_200hz(void)
{
    const float dt  = 0.005f;
    float max_vel   = (s_microsteps == 16U) ? 2400.0f : 1200.0f; /* gentle ~135 deg/s */
    float max_accel = (s_microsteps == 16U) ? 6000.0f : 3000.0f;
    float kp        = 10.0f;
    int32_t err     = s_tgt_step - s_cur_step;
    float abs_err, v_stop, v_cmd, dv, max_dv;

    if (!s_enabled || err == 0) {
        s_vel_f = 0.0f;
        s_vel_sps = 0;
        return;
    }

    abs_err = (float)(err > 0 ? err : -err);
    v_stop  = sqrtf(2.0f * max_accel * abs_err);
    v_cmd   = kp * abs_err;
    if (v_cmd > v_stop)  v_cmd = v_stop;
    if (v_cmd > max_vel) v_cmd = max_vel;
    if (v_cmd < 40.0f)   v_cmd = 40.0f;

    if (err < 0) v_cmd = -v_cmd;

    dv = v_cmd - s_vel_f;
    max_dv = max_accel * dt;
    if (dv > max_dv)       dv = max_dv;
    else if (dv < -max_dv) dv = -max_dv;

    s_vel_f += dv;
    s_vel_sps = (int32_t)s_vel_f;
}
