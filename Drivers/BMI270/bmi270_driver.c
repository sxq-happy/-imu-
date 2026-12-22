#include "bmi270_driver.h"
#include "bmi270_config.h"
#include "bsp_spi1.h"
#include "bsp_time.h"

/* BMI270 Register Addresses */
#define BMI270_REG_CHIP_ID          0x00U
#define BMI270_REG_ERR_REG          0x02U
#define BMI270_REG_STATUS           0x03U
#define BMI270_REG_ACC_X_LSB        0x0CU
#define BMI270_REG_INTERNAL_STATUS  0x21U
#define BMI270_REG_ACC_CONF         0x40U
#define BMI270_REG_ACC_RANGE        0x41U
#define BMI270_REG_GYR_CONF         0x42U
#define BMI270_REG_GYR_RANGE        0x43U
#define BMI270_REG_INIT_CTRL        0x59U
#define BMI270_REG_INIT_ADDR_0      0x5BU
#define BMI270_REG_INIT_ADDR_1      0x5CU
#define BMI270_REG_INIT_DATA        0x5EU
#define BMI270_REG_PWR_CONF         0x7CU
#define BMI270_REG_PWR_CTRL         0x7DU
#define BMI270_REG_CMD              0x7EU

#define BMI270_CHIP_ID_EXPECTED     0x24U
#define BMI270_CMD_SOFT_RESET       0xB6U

/* Scale factors for +/-4g and +/-500 dps */
#define BMI270_ACC_LSB_PER_G        8192.0f
#define BMI270_GYR_LSB_PER_DPS      65.536f

static void bmi270_read_burst(uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint16_t i;
    bsp_spi1_cs_low();
    bsp_spi1_transfer(reg | 0x80U);
    (void)bsp_spi1_transfer(0x00U); /* BMI270 SPI read requires 1 dummy byte! */
    for (i = 0U; i < len; i++) {
        buf[i] = bsp_spi1_transfer(0x00U);
    }
    bsp_spi1_cs_high();
    delay_us(4U);
}

static void bmi270_write_burst(uint8_t reg, const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    bsp_spi1_cs_low();
    bsp_spi1_transfer(reg & 0x7FU);
    for (i = 0U; i < len; i++) {
        (void)bsp_spi1_transfer(buf[i]);
    }
    bsp_spi1_cs_high();
    delay_us(4U);
}

uint8_t bmi270_read_reg(uint8_t reg)
{
    uint8_t val = 0U;
    bmi270_read_burst(reg, &val, 1U);
    return val;
}

void bmi270_write_reg(uint8_t reg, uint8_t val)
{
    bmi270_write_burst(reg, &val, 1U);
}

/* Dummy SPI read to switch BMI270 from default I2C mode into 4-wire SPI mode */
static void bmi270_switch_to_spi(void)
{
    (void)bmi270_read_reg(BMI270_REG_CHIP_ID);
    delay_ms(2U);
}

int bmi270_init(uint8_t *out_chip_id, uint8_t *out_init_status)
{
    uint8_t chip_id = 0U;
    uint8_t status  = 0U;
    uint32_t offset = 0U;
    uint16_t tries  = 0U;

    delay_ms(10U);

    /* 1. Switch into SPI mode and verify CHIP_ID == 0x24 */
    bmi270_switch_to_spi();
    chip_id = bmi270_read_reg(BMI270_REG_CHIP_ID);
    if (out_chip_id) {
        *out_chip_id = chip_id;
    }
    if (chip_id != BMI270_CHIP_ID_EXPECTED) {
        return BMI270_ERR_CHIP_ID;
    }

    /* 2. Soft reset so re-init works cleanly even without power cycle */
    bmi270_write_reg(BMI270_REG_CMD, BMI270_CMD_SOFT_RESET);
    delay_ms(15U);

    /* Soft reset returns BMI270 to I2C mode -> re-enter SPI mode! */
    bmi270_switch_to_spi();
    chip_id = bmi270_read_reg(BMI270_REG_CHIP_ID);
    if (out_chip_id) {
        *out_chip_id = chip_id;
    }
    if (chip_id != BMI270_CHIP_ID_EXPECTED) {
        return BMI270_ERR_CHIP_ID;
    }

    /* 3. Disable advanced power save (PWR_CONF = 0x00), wait >= 450us */
    bmi270_write_reg(BMI270_REG_PWR_CONF, 0x00U);
    delay_ms(2U);

    /* 4. Prepare config file load (INIT_CTRL = 0x00) */
    bmi270_write_reg(BMI270_REG_INIT_CTRL, 0x00U);

    /* 5. Upload official 8192-byte Bosch config file in 32-byte chunks */
    for (offset = 0U; offset < BMI270_CONFIG_FILE_SIZE; offset += 32U) {
        uint16_t addr_word = (uint16_t)(offset >> 1);
        uint8_t  addr_buf[2];
        uint16_t chunk = (uint16_t)((BMI270_CONFIG_FILE_SIZE - offset >= 32U)
                                    ? 32U : (BMI270_CONFIG_FILE_SIZE - offset));

        addr_buf[0] = (uint8_t)(addr_word & 0x0FU);
        addr_buf[1] = (uint8_t)((addr_word >> 4) & 0xFFU);
        bmi270_write_burst(BMI270_REG_INIT_ADDR_0, addr_buf, 2U);
        bmi270_write_burst(BMI270_REG_INIT_DATA, &bmi270_config_file[offset], chunk);
    }

    /* 6. Finish config file load (INIT_CTRL = 0x01) */
    bmi270_write_reg(BMI270_REG_INIT_CTRL, 0x01U);

    /* 7. Poll INTERNAL_STATUS (0x21) until bits[3:0] == 0x01 (init_ok) */
    delay_ms(20U);
    for (tries = 0U; tries < 30U; tries++) {
        status = bmi270_read_reg(BMI270_REG_INTERNAL_STATUS);
        if ((status & 0x0FU) == 0x01U) {
            break;
        }
        delay_ms(5U);
    }
    if (out_init_status) {
        *out_init_status = status;
    }
    if ((status & 0x0FU) != 0x01U) {
        return BMI270_ERR_INIT_FAIL;
    }

    /*
     * 8. Enable Accel + Gyro + Temp in high-performance 200Hz mode:
     *    PWR_CTRL  (0x7D) = 0x0E (temp_en | acc_en | gyr_en)
     *    ACC_CONF  (0x40) = 0xA9 (filter_perf=1, norm_avg4, ODR=200Hz)
     *    ACC_RANGE (0x41) = 0x01 (+/-4g, 8192 LSB/g)
     *    GYR_CONF  (0x42) = 0xE9 (filter_perf=1, noise_perf=1, norm, ODR=200Hz)
     *    GYR_RANGE (0x43) = 0x02 (+/-500 dps, 65.536 LSB/dps)
     *    PWR_CONF  (0x7C) = 0x02 (fifo_self_wake_up=1, adv_power_save=0)
     */
    bmi270_write_reg(BMI270_REG_PWR_CTRL,  0x0EU);
    bmi270_write_reg(BMI270_REG_ACC_CONF,  0xA9U);
    bmi270_write_reg(BMI270_REG_ACC_RANGE, 0x01U);
    bmi270_write_reg(BMI270_REG_GYR_CONF,  0xE9U);
    bmi270_write_reg(BMI270_REG_GYR_RANGE, 0x02U);
    bmi270_write_reg(BMI270_REG_PWR_CONF,  0x02U);
    delay_ms(50U);

    return BMI270_OK;
}

void bmi270_read_raw(bmi270_raw_t *raw)
{
    uint8_t buf[12];
    bmi270_read_burst(BMI270_REG_ACC_X_LSB, buf, 12U);

    raw->ax = (int16_t)((uint16_t)buf[0]  | ((uint16_t)buf[1]  << 8));
    raw->ay = (int16_t)((uint16_t)buf[2]  | ((uint16_t)buf[3]  << 8));
    raw->az = (int16_t)((uint16_t)buf[4]  | ((uint16_t)buf[5]  << 8));
    raw->gx = (int16_t)((uint16_t)buf[6]  | ((uint16_t)buf[7]  << 8));
    raw->gy = (int16_t)((uint16_t)buf[8]  | ((uint16_t)buf[9]  << 8));
    raw->gz = (int16_t)((uint16_t)buf[10] | ((uint16_t)buf[11] << 8));
}

void bmi270_read_scaled(bmi270_scaled_t *out, float gx_bias, float gy_bias, float gz_bias)
{
    bmi270_raw_t r;
    bmi270_read_raw(&r);

    out->ax_g   = (float)r.ax / BMI270_ACC_LSB_PER_G;
    out->ay_g   = (float)r.ay / BMI270_ACC_LSB_PER_G;
    out->az_g   = (float)r.az / BMI270_ACC_LSB_PER_G;
    out->gx_dps = ((float)r.gx / BMI270_GYR_LSB_PER_DPS) - gx_bias;
    out->gy_dps = ((float)r.gy / BMI270_GYR_LSB_PER_DPS) - gy_bias;
    out->gz_dps = ((float)r.gz / BMI270_GYR_LSB_PER_DPS) - gz_bias;
}
