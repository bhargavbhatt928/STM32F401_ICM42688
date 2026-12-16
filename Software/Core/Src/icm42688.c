/*
 * icm42688.c
 *
 *  Created on: Aug 21, 2026
 *      Author: loq
 */
#include "icm42688.h"

// ---- ICM42688 User Bank 0 register map (subset needed here) --------------
#define REG_DEVICE_CONFIG 0x11
#define REG_PWR_MGMT0     0x4E
#define REG_GYRO_CONFIG0  0x4F
#define REG_ACCEL_CONFIG0 0x50
#define REG_TEMP_DATA1    0x1D  // 14 bytes follow: temp, accel x3, gyro x3
#define REG_WHO_AM_I      0x75

#define DEVICE_CONFIG_SOFT_RESET_BIT 0x01

// PWR_MGMT0: enable accel + gyro in low-noise (LN) mode.
// bits[3:2] = GYRO_MODE (11 = Low Noise), bits[1:0] = ACCEL_MODE (11 = Low Noise)
#define PWR_MGMT0_ACCEL_GYRO_LN 0x0F

// ICM42688 SPI protocol: bit7 of the address byte selects read (1) vs
// write (0); bits[6:0] are the 7-bit register address.
#define SPI_READ_BIT 0x80

static inline void cs_select(icm42688_t *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
}

static inline void cs_deselect(icm42688_t *dev) {
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
}

static bool write_reg(icm42688_t *dev, uint8_t reg, uint8_t value) {
    uint8_t buf[2] = {(uint8_t)(reg & 0x7F), value};
    cs_select(dev);
    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(dev->hspi, buf, sizeof(buf), ICM42688_SPI_TIMEOUT_MS);
    cs_deselect(dev);
    return status == HAL_OK;
}

static bool read_regs(icm42688_t *dev, uint8_t reg, uint8_t *dst, size_t len) {
    uint8_t addr = (uint8_t)(reg | SPI_READ_BIT);
    cs_select(dev);
    HAL_StatusTypeDef status =
        HAL_SPI_Transmit(dev->hspi, &addr, 1, ICM42688_SPI_TIMEOUT_MS);
    if (status != HAL_OK) {
        cs_deselect(dev);
        return false;
    }
    status = HAL_SPI_Receive(dev->hspi, dst, (uint16_t)len, ICM42688_SPI_TIMEOUT_MS);
    cs_deselect(dev);
    return status == HAL_OK;
}

static float accel_sensitivity_lsb_per_g(icm42688_accel_fs_t fs) {
    switch (fs) {
        case ICM42688_ACCEL_FS_16G: return 2048.0f;
        case ICM42688_ACCEL_FS_8G:  return 4096.0f;
        case ICM42688_ACCEL_FS_4G:  return 8192.0f;
        case ICM42688_ACCEL_FS_2G:  return 16384.0f;
        default:                    return 2048.0f;
    }
}

static float gyro_sensitivity_lsb_per_dps(icm42688_gyro_fs_t fs) {
    switch (fs) {
        case ICM42688_GYRO_FS_2000DPS: return 16.4f;
        case ICM42688_GYRO_FS_1000DPS: return 32.8f;
        case ICM42688_GYRO_FS_500DPS:  return 65.5f;
        case ICM42688_GYRO_FS_250DPS:  return 131.0f;
        case ICM42688_GYRO_FS_125DPS:  return 262.0f;
        default:                       return 16.4f;
    }
}

bool icm42688_who_am_i(icm42688_t *dev, uint8_t *who_am_i_out) {
    return read_regs(dev, REG_WHO_AM_I, who_am_i_out, 1);
}

bool icm42688_reset(icm42688_t *dev) {
    if (!write_reg(dev, REG_DEVICE_CONFIG, DEVICE_CONFIG_SOFT_RESET_BIT)) {
        return false;
    }
    HAL_Delay(2);  // datasheet: allow >=1ms after soft reset
    return true;
}

bool icm42688_init(icm42688_t *dev, icm42688_accel_fs_t accel_fs,
                    icm42688_gyro_fs_t gyro_fs, icm42688_odr_t odr) {
    // CS idles high (inactive). CubeMX already configured the pin as a
    // GPIO output; we just make sure it starts deselected.
    cs_deselect(dev);

    dev->accel_fs = accel_fs;
    dev->gyro_fs  = gyro_fs;
    dev->accel_sens_lsb_per_g  = accel_sensitivity_lsb_per_g(accel_fs);
    dev->gyro_sens_lsb_per_dps = gyro_sensitivity_lsb_per_dps(gyro_fs);

    if (!icm42688_reset(dev)) {
        return false;
    }

    uint8_t who_am_i = 0;
    if (!icm42688_who_am_i(dev, &who_am_i) || who_am_i != ICM42688_WHO_AM_I_VAL) {
        return false;
    }

    // ACCEL_CONFIG0: [7:5] ACCEL_FS_SEL, [3:0] ACCEL_ODR
    if (!write_reg(dev, REG_ACCEL_CONFIG0, (uint8_t)((accel_fs << 5) | (odr & 0x0F)))) {
        return false;
    }

    // GYRO_CONFIG0: [7:5] GYRO_FS_SEL, [3:0] GYRO_ODR
    if (!write_reg(dev, REG_GYRO_CONFIG0, (uint8_t)((gyro_fs << 5) | (odr & 0x0F)))) {
        return false;
    }

    // Turn on accel + gyro in low-noise mode.
    if (!write_reg(dev, REG_PWR_MGMT0, PWR_MGMT0_ACCEL_GYRO_LN)) {
        return false;
    }

    // Datasheet: allow 200us-ish before sensor data is valid after enabling;
    // a millisecond of margin is cheap and safe here.
    HAL_Delay(1);

    return true;
}

bool icm42688_read(icm42688_t *dev, icm42688_data_t *out) {
    // TEMP_DATA1/0, ACCEL_DATA_X1/X0, Y1/Y0, Z1/Z0, GYRO_DATA_X1/X0, Y1/Y0, Z1/Z0
    // = 14 bytes total, big-endian 16-bit values, starting at REG_TEMP_DATA1.
    uint8_t raw[14];
    if (!read_regs(dev, REG_TEMP_DATA1, raw, sizeof(raw))) {
        return false;
    }

    int16_t temp_raw  = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t accel_x   = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t accel_y   = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t accel_z   = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t gyro_x    = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t gyro_y    = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gyro_z    = (int16_t)((raw[12] << 8) | raw[13]);

    // Datasheet formula: Temperature (C) = (raw / 132.48) + 25
    out->temp_c = ((float)temp_raw / 132.48f) + 25.0f;

    out->accel_g[0] = (float)accel_x / dev->accel_sens_lsb_per_g;
    out->accel_g[1] = (float)accel_y / dev->accel_sens_lsb_per_g;
    out->accel_g[2] = (float)accel_z / dev->accel_sens_lsb_per_g;

    out->gyro_dps[0] = (float)gyro_x / dev->gyro_sens_lsb_per_dps;
    out->gyro_dps[1] = (float)gyro_y / dev->gyro_sens_lsb_per_dps;
    out->gyro_dps[2] = (float)gyro_z / dev->gyro_sens_lsb_per_dps;

    return true;
}

