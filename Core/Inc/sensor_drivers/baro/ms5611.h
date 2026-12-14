/* MS5611-01BA03 barometer driver over SPI (mode 0/3, max 20 MHz): non-blocking
 * state machine advanced by ms5611_update(), CRC-checked PROM, SI-unit output. */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sensor_drivers/spi_dev.h"
#include "utils/attributes.h"
#include "main.h" // STM32 HAL types: GPIO_TypeDef, SPI_HandleTypeDef
#include "sensor_drivers/baro/ms5611_math.h"

/* ========================================================
 * ms5611_sample_t - compensated barometer output
 * ======================================================== */
typedef struct
{
    float pressure_pa;     /* compensated pressure, Pa */
    float temperature_c;   /* compensated temperature, degC */
    uint32_t timestamp_us; /* host us (DWT) at end of conversion */
    float dt_s;            /* interval since previous published sample, s; 0 = unknown */
} ms5611_sample_t;

/* ==================
 * Configuration
 * =================== */
typedef enum
{
    MS5611_OSR_256  = 0x00, /* 0.54 ms typ, 0.065 mbar RMS */
    MS5611_OSR_512  = 0x02, /* 1.06 ms typ, 0.042 mbar RMS */
    MS5611_OSR_1024 = 0x04, /* 2.08 ms typ, 0.027 mbar RMS */
    MS5611_OSR_2048 = 0x06, /* 4.13 ms typ, 0.018 mbar RMS */
    MS5611_OSR_4096 = 0x08, /* 8.22 ms typ, 0.012 mbar RMS */
} ms5611_osr_t;

typedef struct
{
    ms5611_osr_t osr; /* oversampling ratio for both P and T */
} ms5611_config_t;

ms5611_config_t ms5611_config_rocket_default(void);

typedef enum
{
    MS5611_STATE_CONVERT_D1, /* send D1 conversion command (entry point only) */
    MS5611_STATE_WAIT_D1,    /* wait for D1 -> read D1 + send D2 */
    MS5611_STATE_WAIT_D2,    /* wait for D2 -> read D2 + compute + send D1 */
} ms5611_state_t;

/* =====================
 * MS5611 Driver
 * ===================== */
typedef struct
{
    /* Hardware */
    spi_dev_t dev;

    ms5611_state_t state;
    bool initialized;
    bool new_data;

    ms5611_osr_t osr;
    uint32_t conv_time_us;

    uint16_t cal[6];
    uint32_t raw_d1;
    uint32_t raw_d2;
    uint8_t temp_countdown; /* pressure-only cycles left before D2 is due */

    uint32_t conv_start_us;
    uint32_t d1_read_us; /* when raw_d1 was read: the sample's time */

    ms5611_sample_t last_sample;
} ms5611_t;

WARN_UNUSED bool ms5611_init(ms5611_t *self, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin,
                             const ms5611_config_t *cfg);
void ms5611_update(ms5611_t *self);
/* Copy out the sample published since the last take; false if there is none. */
bool ms5611_take(ms5611_t *self, ms5611_sample_t *out);
