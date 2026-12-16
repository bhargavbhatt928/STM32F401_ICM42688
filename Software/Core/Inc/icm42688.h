/*
 * icm42688.h
 *
 *  Created on: Sep 27, 2026
 *      Author: loq
 */

#ifndef INC_ICM42688_H_
#define INC_ICM42688_H_

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "main.h"  // pulls in the HAL headers CubeMX selected for your MCU

#ifdef __cplusplus
extern "C" {
#endif

// Expected value of the WHO_AM_I register.
#define ICM42688_WHO_AM_I_VAL 0x47

// Max SPI clock the ICM-42688-P supports for register/sensor-data access.
#define ICM42688_SPI_MAX_HZ (24 * 1000 * 1000)

// SPI transaction timeout passed to HAL_SPI_Transmit/Receive (ms).
#define ICM42688_SPI_TIMEOUT_MS 10

typedef enum {
    ICM42688_ACCEL_FS_16G = 0x00,
    ICM42688_ACCEL_FS_8G  = 0x01,
    ICM42688_ACCEL_FS_4G  = 0x02,
    ICM42688_ACCEL_FS_2G  = 0x03,
} icm42688_accel_fs_t;

typedef enum {
    ICM42688_GYRO_FS_2000DPS = 0x00,
    ICM42688_GYRO_FS_1000DPS = 0x01,
    ICM42688_GYRO_FS_500DPS  = 0x02,
    ICM42688_GYRO_FS_250DPS  = 0x03,
    ICM42688_GYRO_FS_125DPS  = 0x04,
} icm42688_gyro_fs_t;

typedef enum {
    ICM42688_ODR_1KHZ  = 0x06,
    ICM42688_ODR_500HZ = 0x0F,
    ICM42688_ODR_200HZ = 0x07,
    ICM42688_ODR_100HZ = 0x08,
    ICM42688_ODR_50HZ  = 0x09,
} icm42688_odr_t;

typedef struct {
    SPI_HandleTypeDef *hspi;        // e.g. &hspi1, set up by CubeMX
    GPIO_TypeDef       *cs_port;    // e.g. IMU_CS_GPIO_Port
    uint16_t             cs_pin;     // e.g. IMU_CS_Pin
    icm42688_accel_fs_t accel_fs;
    icm42688_gyro_fs_t  gyro_fs;
    float accel_sens_lsb_per_g;   // derived from accel_fs, filled by init
    float gyro_sens_lsb_per_dps;  // derived from gyro_fs, filled by init
} icm42688_t;

typedef struct {
    float accel_g[3];   // acceleration in g,   [x, y, z]
    float gyro_dps[3];  // angular rate in dps,  [x, y, z]
    float temp_c;        // die temperature in Celsius
} icm42688_data_t;

/**
 * Bring the ICM42688 up in low-noise mode with the given full-scale
 * ranges and output data rate.
 *
 * @param dev       Device handle; hspi/cs_port/cs_pin must already be set
 *                   by the caller before calling this. The SPI peripheral
 *                   itself and the CS pin's GPIO mode must already be
 *                   initialized (CubeMX's MX_SPIx_Init()/MX_GPIO_Init()).
 * @param accel_fs  Accelerometer full-scale range
 * @param gyro_fs   Gyroscope full-scale range
 * @param odr       Output data rate for both accel and gyro
 *
 * @return true on success (WHO_AM_I matched and device configured),
 *         false otherwise.
 */
bool icm42688_init(icm42688_t *dev, icm42688_accel_fs_t accel_fs,
                    icm42688_gyro_fs_t gyro_fs, icm42688_odr_t odr);

/**
 * Read the WHO_AM_I register. Should return ICM42688_WHO_AM_I_VAL (0x47).
 */
bool icm42688_who_am_i(icm42688_t *dev, uint8_t *who_am_i_out);

/**
 * Read accelerometer, gyro, and temperature, converted into physical
 * units (g, dps, Celsius).
 */
bool icm42688_read(icm42688_t *dev, icm42688_data_t *out);

/**
 * Trigger a soft reset of the device (equivalent to a power cycle).
 * Waits ~2ms afterward for the device to come back up, per datasheet.
 */
bool icm42688_reset(icm42688_t *dev);

#ifdef __cplusplus
}
#endif


#endif /* INC_ICM42688_H_ */
