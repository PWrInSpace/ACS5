#include "sensor_drivers/baro/ms5611.h"
#include "utils/timestamp.h" // timestamp_us()
#include "FreeRTOS.h"
#include "task.h"


/* Command Definitions */
enum
{
    CMD_RESET      = 0x1E,
    CMD_ADC_READ   = 0x00,
    CMD_PROM_READ  = 0xA0,
    CMD_CONVERT_D1 = 0x40, /* Pressure */
    CMD_CONVERT_D2 = 0x50, /* Temperature */
};

/* State machine (driver-internal; stored as ms5611_t.state) */
typedef enum
{
    STATE_CONVERT_D1, /* send D1 conversion command (entry point only) */
    STATE_WAIT_D1,    /* wait for D1 -> read D1 + send D2 */
    STATE_WAIT_D2,    /* wait for D2 -> read D2 + compute + send D1 */
} ms5611_state_t;

/* Pressure samples between temperature refreshes; at a 10 ms poll the
 * compensation temperature stays under ~0.2 s old. */
#define MS5611_TEMP_EVERY_N 16U

/* Datasheet SCLK maximum for the SPI protocol. */
#define MS5611_MAX_SCK_HZ 20000000U

static uint32_t conversion_time_us(ms5611_osr_t osr)
{
    /* Datasheet maximum conversion time per OSR (table "Conversion time tc"),
     * not the typical - the part is read the moment this expires. */
    switch (osr)
    {
        case MS5611_OSR_256:  return 600;
        case MS5611_OSR_512:  return 1170;
        case MS5611_OSR_1024: return 2280;
        case MS5611_OSR_2048: return 4540;
        case MS5611_OSR_4096: return 9040;
        default:              return 9040;
    }
}

static bool send_command(ms5611_t *self, uint8_t cmd)
{
    return spi_dev_cmd_read(&self->dev, cmd, NULL, 0);
}

static bool read_adc(ms5611_t *self, uint32_t *result)
{
    uint8_t rx[3] = {0};

    if (!spi_dev_cmd_read(&self->dev, CMD_ADC_READ, rx, sizeof rx))
        return false;

    /* The part answers 0 to a read before the conversion finished or a repeated read. */
    const uint32_t v = ((uint32_t)rx[0] << 16) | ((uint32_t)rx[1] << 8) | rx[2];
    if (v == 0U)
        return false;
    *result = v;
    return true;
}

static bool read_prom(ms5611_t *self, uint16_t prom[8])
{
    for (uint8_t i = 0; i < 8; i++)
    {
        uint8_t rx[2] = {0};

        if (!spi_dev_cmd_read(&self->dev, CMD_PROM_READ + (i * 2), rx, sizeof rx))
            return false;

        prom[i] = (rx[0] << 8) | rx[1];
    }
    return true;
}

bool ms5611_init(ms5611_t *self, SPI_HandleTypeDef *spi,
                 GPIO_TypeDef *cs_port, uint16_t cs_pin,
                 const ms5611_config_t *cfg)
{
    spi_dev_init(&self->dev, spi, cs_port, cs_pin, MS5611_MAX_SCK_HZ);
    self->osr          = cfg->osr;
    self->conv_time_us = conversion_time_us(self->osr);

    if (!send_command(self, CMD_RESET)) return false;

    // Reset takes ~3 ms.
    vTaskDelay(pdMS_TO_TICKS(5));

    uint16_t prom[8] = {0};
    if (!read_prom(self, prom)) return false;

    // Reject a CRC failure and the all-0/all-1 PROM a dead bus returns.
    if (!ms5611_verify_crc4(prom) || !ms5611_prom_plausible(prom))
    {
        return false;
    }

    // Save C1-C6 (Addresses 1-6)
    for (int i = 0; i < 6; i++)
    {
        self->cal[i] = prom[i + 1];
    }

    self->initialized      = true;
    self->state            = STATE_CONVERT_D1;
    self->raw_d1           = 0;
    self->raw_d2           = 0;
    self->temp_countdown   = 0;   /* first cycle must read D2: nothing to reuse */
    self->prev_publish_us  = 0;   /* first publish reports dt_s = 0 (no previous) */
    return true;
}

static void compute_and_publish(ms5611_t *self)
{
    float pressure_pa = 0;
    float temperature_c = 0;

    ms5611_compensate(self->raw_d1, self->raw_d2, self->cal, &pressure_pa, &temperature_c);

    /* A premature ADC read compensates to a non-positive pressure, whose altitude is
     * NaN; consumers hold the last sample, so a poisoned one would never wash out. */
    if (!(pressure_pa > 0.0f))
        return;

    /* The pressure is from the D1 conversion; on a temperature cycle the publish
     * comes one poll later, so the publish time would skew dt_s. */
    const uint32_t now_us = self->d1_read_us;

    self->last_sample.pressure_pa   = pressure_pa;
    self->last_sample.temperature_c = temperature_c;
    self->last_sample.dt_s          = ms5611_interval_s(now_us, self->prev_publish_us);
    self->last_sample.timestamp_us  = now_us;
    self->prev_publish_us           = now_us;
    self->new_data = true;
}

/* Kick off the next pressure conversion; on SPI failure the entry state retries
 * it on the following call. */
static void start_pressure_conversion(ms5611_t *self)
{
    if (send_command(self, CMD_CONVERT_D1 + (uint8_t)self->osr))
    {
        self->conv_start_us = timestamp_us();
        self->state         = STATE_WAIT_D1;
    }
    else
    {
        self->state = STATE_CONVERT_D1;
    }
}

void ms5611_update(ms5611_t *self)
{
    if (!self->initialized) return;

    switch (self->state)
    {
        case STATE_CONVERT_D1:
            start_pressure_conversion(self);
            break;

        case STATE_WAIT_D1:
            if ((timestamp_us() - self->conv_start_us) >= self->conv_time_us)
            {
                if (!read_adc(self, &self->raw_d1))
                {
                    self->state = STATE_CONVERT_D1; // Retry on fail
                    break;
                }
                self->d1_read_us = timestamp_us();

                /* Die temperature moves in seconds: refreshing D2 every cycle would
                 * halve the pressure rate for no measurable correction. */
                if (self->temp_countdown == 0U)
                {
                    if (send_command(self, CMD_CONVERT_D2 + (uint8_t)self->osr))
                    {
                        self->conv_start_us = timestamp_us();
                        self->state = STATE_WAIT_D2;
                    }
                    else
                    {
                        /* Else WAIT_D1 never publishes again; temp_countdown stays 0
                         * so D2 is retried next cycle. */
                        start_pressure_conversion(self);
                    }
                    break;
                }

                self->temp_countdown--;
                compute_and_publish(self);
                start_pressure_conversion(self);
            }
            break;

        case STATE_WAIT_D2:
            if ((timestamp_us() - self->conv_start_us) >= self->conv_time_us)
            {
                if (read_adc(self, &self->raw_d2))
                {
                    self->temp_countdown = MS5611_TEMP_EVERY_N - 1U;
                    compute_and_publish(self);
                }
                start_pressure_conversion(self);
            }
            break;
    }
}

bool ms5611_take(ms5611_t *self, ms5611_sample_t *out)
{
    if (!self->new_data)
        return false;
    *out = self->last_sample;
    self->new_data = false;
    return true;
}

ms5611_config_t ms5611_config_rocket_default(void)
{
    return (ms5611_config_t){
        .osr = MS5611_OSR_4096,
    };
}
