/* TDK IIM-42653 6-axis IMU driver over SPI (mode 0/3, max 24 MHz); SI-unit output.
 * Board: SPI2 PB13/PB14/PB15 with IOSwap (Meteor SDI/SDO nets), CS PD13, INT1 PD11, INT2 PD12. */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sensor_drivers/spi_dev.h"
#include "utils/attributes.h"
#include "utils/axes_remap.h"
#include "main.h" // STM32 HAL types: GPIO_TypeDef, SPI_HandleTypeDef
#include "spi.h"  // SPI_HandleTypeDef

/* ====================================================
 * iim42653_sample_t - one converted sample
 * ==================================================== */

typedef struct
{
    float accel_mps2[3];     /* X, Y, Z - body frame, m/s^2 */
    float gyro_rads[3];      /* X, Y, Z - body frame, rad/s */
    float accel_raw_mps2[3]; /* as the chip reported it, before cfg.axes */
    float gyro_raw_rads[3];
    bool accel_clipped;   /* an accel axis sat at full scale */
    bool gyro_clipped[3]; /* per raw (chip) gyro axis, before cfg.axes */
} iim42653_sample_t;

/* ============
 * Config enums
 * ============ */

/* Gyroscope full-scale range. Bits [7:5] of GYRO_CONFIG0. */
typedef enum
{
    IIM42653_GYRO_FSR_DPS_4000  = 0 << 5, /* +/-4000  deg/s, sensitivity =    8.2 LSB/deg/s */
    IIM42653_GYRO_FSR_DPS_2000  = 1 << 5, /* +/-2000  deg/s, sensitivity =   16.4 LSB/deg/s */
    IIM42653_GYRO_FSR_DPS_1000  = 2 << 5, /* +/-1000  deg/s, sensitivity =   32.8 LSB/deg/s */
    IIM42653_GYRO_FSR_DPS_500   = 3 << 5, /* +/-500   deg/s, sensitivity =   65.5 LSB/deg/s */
    IIM42653_GYRO_FSR_DPS_250   = 4 << 5, /* +/-250   deg/s, sensitivity =  131.0 LSB/deg/s */
    IIM42653_GYRO_FSR_DPS_125   = 5 << 5, /* +/-125   deg/s, sensitivity =  262.0 LSB/deg/s */
    IIM42653_GYRO_FSR_DPS_62_5  = 6 << 5, /* +/-62.5  deg/s, sensitivity =  524.3 LSB/deg/s */
    IIM42653_GYRO_FSR_DPS_31_25 = 7 << 5, /* +/-31.25 deg/s, sensitivity = 1048.6 LSB/deg/s */
} iim42653_gyro_fsr_t;

/* Accelerometer full-scale range. Bits [7:5] of ACCEL_CONFIG0. */
typedef enum
{
    IIM42653_ACCEL_FSR_G_32 = 0 << 5, /* +/-32 g, sensitivity = 1024 LSB/g */
    IIM42653_ACCEL_FSR_G_16 = 1 << 5, /* +/-16 g, sensitivity = 2048 LSB/g */
    IIM42653_ACCEL_FSR_G_8  = 2 << 5, /* +/-8  g, sensitivity = 4096 LSB/g */
    IIM42653_ACCEL_FSR_G_4  = 3 << 5, /* +/-4  g, sensitivity = 8192 LSB/g */
} iim42653_accel_fsr_t;

/* Gyroscope output data rate. Bits [3:0] of GYRO_CONFIG0. */
typedef enum
{
    IIM42653_GYRO_ODR_HZ_32000 = 0x01,
    IIM42653_GYRO_ODR_HZ_16000 = 0x02,
    IIM42653_GYRO_ODR_HZ_8000  = 0x03,
    IIM42653_GYRO_ODR_HZ_4000  = 0x04,
    IIM42653_GYRO_ODR_HZ_2000  = 0x05,
    IIM42653_GYRO_ODR_HZ_1000  = 0x06, /* default */
    IIM42653_GYRO_ODR_HZ_500   = 0x0F,
    IIM42653_GYRO_ODR_HZ_200   = 0x07,
    IIM42653_GYRO_ODR_HZ_100   = 0x08,
    IIM42653_GYRO_ODR_HZ_50    = 0x09,
    IIM42653_GYRO_ODR_HZ_25    = 0x0A,
    IIM42653_GYRO_ODR_HZ_12_5  = 0x0B,
} iim42653_gyro_odr_t;

/* Accelerometer output data rate. Bits [3:0] of ACCEL_CONFIG0. */
typedef enum
{
    IIM42653_ACCEL_ODR_HZ_32000 = 0x01,
    IIM42653_ACCEL_ODR_HZ_16000 = 0x02,
    IIM42653_ACCEL_ODR_HZ_8000  = 0x03,
    IIM42653_ACCEL_ODR_HZ_4000  = 0x04,
    IIM42653_ACCEL_ODR_HZ_2000  = 0x05,
    IIM42653_ACCEL_ODR_HZ_1000  = 0x06, /* default */
    IIM42653_ACCEL_ODR_HZ_500   = 0x0F,
    IIM42653_ACCEL_ODR_HZ_200   = 0x07,
    IIM42653_ACCEL_ODR_HZ_100   = 0x08,
    IIM42653_ACCEL_ODR_HZ_50    = 0x09,
    IIM42653_ACCEL_ODR_HZ_25    = 0x0A,
    IIM42653_ACCEL_ODR_HZ_12_5  = 0x0B,
} iim42653_accel_odr_t;

/* UI filter order (for both gyro and accel). */
typedef enum
{
    IIM42653_FILTER_ORDER_FIRST  = 0,
    IIM42653_FILTER_ORDER_SECOND = 1,
    IIM42653_FILTER_ORDER_THIRD  = 2,
} iim42653_filter_order_t;

/* UI filter bandwidth selection (fraction of ODR). LN mode. */
typedef enum
{
    IIM42653_FILTER_BW_ODR_DIV_2  = 0,
    IIM42653_FILTER_BW_ODR_DIV_4  = 1,
    IIM42653_FILTER_BW_ODR_DIV_5  = 2,
    IIM42653_FILTER_BW_ODR_DIV_8  = 3,
    IIM42653_FILTER_BW_ODR_DIV_10 = 4,
    IIM42653_FILTER_BW_ODR_DIV_16 = 5,
    IIM42653_FILTER_BW_ODR_DIV_20 = 6,
    IIM42653_FILTER_BW_ODR_DIV_40 = 7,
} iim42653_filter_bw_t;

/* Temperature sensor filter bandwidth. Bits [7:5] of GYRO_CONFIG1. */
typedef enum
{
    IIM42653_TEMP_FILTER_BW_HZ_4000 = 0, /* default - not recommended (noisy) */
    IIM42653_TEMP_FILTER_BW_HZ_170  = 1,
    IIM42653_TEMP_FILTER_BW_HZ_82   = 2,
    IIM42653_TEMP_FILTER_BW_HZ_40   = 3, /* recommended for flight */
    IIM42653_TEMP_FILTER_BW_HZ_20   = 4,
    IIM42653_TEMP_FILTER_BW_HZ_10   = 5,
    IIM42653_TEMP_FILTER_BW_HZ_5    = 6,
} iim42653_temp_filter_bw_t;

/* Anti-alias filter preset for one 3 dB bandwidth; the three values are coupled,
 * so copy a whole row of the datasheet AAF table (section 5.3). */
typedef struct
{
    uint8_t delt;
    uint16_t deltsqr;
    uint8_t bitshift;
} iim42653_aaf_bw_t;

/* ====================
 * Driver configuration
 * ==================== */

typedef struct
{
    iim42653_gyro_fsr_t gyro_fsr;
    iim42653_gyro_odr_t gyro_odr;
    iim42653_accel_fsr_t accel_fsr;
    iim42653_accel_odr_t accel_odr;
    iim42653_filter_order_t gyro_filter_order;
    iim42653_filter_order_t accel_filter_order;
    iim42653_filter_bw_t gyro_filter_bw;
    iim42653_filter_bw_t accel_filter_bw;
    iim42653_temp_filter_bw_t temp_filter_bw;
    iim42653_aaf_bw_t gyro_aaf;
    iim42653_aaf_bw_t accel_aaf;
    axes_remap_t axes; /* sensor to body; configure() rejects a reflection */
} iim42653_config_t;

/* Rocket defaults: +/-2000 dps and +/-32 g at 1 kHz, 2nd-order ODR/8 UI filters,
 * 536 Hz AAF, factory notch, 40 Hz temperature filter; remap left unset. */
iim42653_config_t iim42653_config_rocket_default(void);

/* ==================
 * IIM-42653 Driver
 * ================== */

typedef struct
{
    /* Hardware */
    spi_dev_t dev;

    iim42653_config_t config;
    uint8_t current_bank; /* cached selected register bank */
    bool initialized;
    bool configured; /* read() needs cfg.axes, which only configure() installs */

    /* Scale factors: raw * scale = SI unit */
    float accel_scale; /* LSB -> m/s^2 */
    float gyro_scale;  /* LSB -> rad/s */
} iim42653_t;

/* Datasheet waits: after a soft reset before the next access, and from sensors on to valid data. */
#define IIM42653_SOFT_RESET_MS 2U
#define IIM42653_STARTUP_MS    50U

/* Select bank 0 and command a soft reset; wait IIM42653_SOFT_RESET_MS before init_after_reset(). */
WARN_UNUSED bool iim42653_reset(iim42653_t *self, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port,
                                uint16_t cs_pin);

/* WHO_AM_I check and SPI/clock interface setup; false on comm failure or wrong ID. */
WARN_UNUSED bool iim42653_init_after_reset(iim42653_t *self);

/* reset(), the soft-reset wait (blocking), init_after_reset(). */
WARN_UNUSED bool iim42653_init(iim42653_t *self, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port,
                               uint16_t cs_pin);

/* Configure ODR, FSR, filters, interrupts. Call after init(), before read(); sensors are
 * powered on at the end of this call and give valid data IIM42653_STARTUP_MS later. */
WARN_UNUSED bool iim42653_configure(iim42653_t *self, const iim42653_config_t *cfg);

/* Burst-read temperature, accel, gyro and INT_STATUS; false on SPI error, invalid
 * data, or no new sample since the last read. Converts to SI units. */
WARN_UNUSED bool iim42653_read(iim42653_t *self, iim42653_sample_t *sample);
