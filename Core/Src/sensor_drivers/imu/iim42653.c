/* IIM-42653 IMU driver: register map and sample conversion; SPI goes through spi_dev. */

#include "sensor_drivers/imu/iim42653.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "utils/mathx.h"
#include "utils/timestamp.h"

/* FreeRTOS */
#include "FreeRTOS.h"
#include "task.h"

/* ======================
 * IIM-42653 Register Map
 * ====================== */

/* BANK 0 (default) */
enum
{
    IIM42653_REG_DEVICE_CONFIG      = 0x11,
    IIM42653_REG_DRIVE_CONFIG       = 0x13,
    IIM42653_REG_INT_CONFIG         = 0x14,
    IIM42653_REG_FIFO_CONFIG        = 0x16,
    IIM42653_REG_TEMP_DATA1         = 0x1D,
    IIM42653_REG_TEMP_DATA0         = 0x1E,
    IIM42653_REG_ACCEL_DATA_X1      = 0x1F,
    IIM42653_REG_ACCEL_DATA_X0      = 0x20,
    IIM42653_REG_ACCEL_DATA_Y1      = 0x21,
    IIM42653_REG_ACCEL_DATA_Y0      = 0x22,
    IIM42653_REG_ACCEL_DATA_Z1      = 0x23,
    IIM42653_REG_ACCEL_DATA_Z0      = 0x24,
    IIM42653_REG_GYRO_DATA_X1       = 0x25,
    IIM42653_REG_GYRO_DATA_X0       = 0x26,
    IIM42653_REG_GYRO_DATA_Y1       = 0x27,
    IIM42653_REG_GYRO_DATA_Y0       = 0x28,
    IIM42653_REG_GYRO_DATA_Z1       = 0x29,
    IIM42653_REG_GYRO_DATA_Z0       = 0x2A,
    IIM42653_REG_INT_STATUS         = 0x2D,
    IIM42653_REG_INTF_CONFIG0       = 0x4C,
    IIM42653_REG_INTF_CONFIG1       = 0x4D,
    IIM42653_REG_PWR_MGMT0          = 0x4E,
    IIM42653_REG_GYRO_CONFIG0       = 0x4F,
    IIM42653_REG_ACCEL_CONFIG0      = 0x50,
    IIM42653_REG_GYRO_CONFIG1       = 0x51,
    IIM42653_REG_GYRO_ACCEL_CONFIG0 = 0x52,
    IIM42653_REG_ACCEL_CONFIG1      = 0x53,
    IIM42653_REG_TMST_CONFIG        = 0x54,
    IIM42653_REG_INT_CONFIG0        = 0x63,
    IIM42653_REG_INT_CONFIG1        = 0x64,
    IIM42653_REG_INT_SOURCE0        = 0x65,
    IIM42653_REG_INT_SOURCE1        = 0x66,
    IIM42653_REG_INT_SOURCE3        = 0x68,
    IIM42653_REG_WHO_AM_I           = 0x75,
    IIM42653_REG_REG_BANK_SEL       = 0x76,
};

/* BANK 1 */
enum
{
    IIM42653_REG_SENSOR_CONFIG0       = 0x03,
    IIM42653_REG_GYRO_CONFIG_STATIC2  = 0x0B,
    IIM42653_REG_GYRO_CONFIG_STATIC3  = 0x0C,
    IIM42653_REG_GYRO_CONFIG_STATIC4  = 0x0D,
    IIM42653_REG_GYRO_CONFIG_STATIC5  = 0x0E,
    IIM42653_REG_GYRO_CONFIG_STATIC6  = 0x0F, /* X NF_COSWZ[7:0] */
    IIM42653_REG_GYRO_CONFIG_STATIC7  = 0x10, /* Y NF_COSWZ[7:0] */
    IIM42653_REG_GYRO_CONFIG_STATIC8  = 0x11, /* Z NF_COSWZ[7:0] */
    IIM42653_REG_GYRO_CONFIG_STATIC9  = 0x12, /* NF_COSWZ[8] + SEL */
    IIM42653_REG_GYRO_CONFIG_STATIC10 = 0x13, /* NF_BW_SEL [6:4] */
    IIM42653_REG_INTF_CONFIG4         = 0x7A,
    IIM42653_REG_INTF_CONFIG5         = 0x7B,
    IIM42653_REG_INTF_CONFIG6         = 0x7C,
};

/* BANK 2 */
enum
{
    IIM42653_REG_ACCEL_CONFIG_STATIC2 = 0x03,
    IIM42653_REG_ACCEL_CONFIG_STATIC3 = 0x04,
    IIM42653_REG_ACCEL_CONFIG_STATIC4 = 0x05,
};

/* Register bit values / masks - Bank 0 */
enum
{
    IIM42653_REG_SOFT_RESET_EN                 = 0x01,    /* DEVICE_CONFIG */
    IIM42653_REG_SPI_SLEW_DEFAULT              = 0x05,    /* DRIVE_CONFIG */
    IIM42653_REG_INT_ACTIVE_HIGH_PP_PULSE      = 0x03,    /* INT_CONFIG */
    IIM42653_REG_FIFO_BYPASS                   = 0x00,    /* FIFO_CONFIG */
    IIM42653_REG_DATA_RDY_INT                  = 0x08,    /* INT_STATUS */
    IIM42653_REG_INTF0_BIGENDIAN_SPI_ONLY      = 0x33,    /* INTF_CONFIG0 */
    IIM42653_REG_CLKSEL_MASK                   = 0x03,    /* INTF_CONFIG1 */
    IIM42653_REG_CLKSEL_PLL_AUTO               = 0x01,    /* INTF_CONFIG1 */
    IIM42653_REG_PWR_OFF                       = 0x00,    /* PWR_MGMT0 */
    IIM42653_REG_PWR_GYRO_ACCEL_LN             = 0x0F,    /* PWR_MGMT0 */
    IIM42653_REG_PWR_SENSOR_MASK               = 0x0F,    /* PWR_MGMT0 */
    IIM42653_REG_GYRO_CFG1_FILTER_MASK         = 0xEC,    /* GYRO_CONFIG1 */
    IIM42653_REG_ACCEL_CFG1_FILT_ORD_MASK      = 0x18,    /* ACCEL_CONFIG1 */
    IIM42653_REG_TMST_EN_1US                   = 0x21,    /* TMST_CONFIG */
    IIM42653_REG_INT_CFG0_DRDY_CLEAR_ON_STATUS = 0x00,    /* INT_CONFIG0 */
    IIM42653_REG_INT_ASYNC_RESET_BIT           = 1U << 4, /* INT_CONFIG1 */
    IIM42653_REG_UI_DRDY_INT1_EN               = 0x08,    /* INT_SOURCE0 */
    IIM42653_REG_WHO_AM_I_VALUE                = 0x44,    /* WHO_AM_I */
};

/* Register bit values / masks - Bank 1 */
enum
{
    IIM42653_REG_GYRO_AAF_DIS = 0x02, /* GYRO_CONFIG_STATIC2 */
    IIM42653_REG_GYRO_NF_DIS  = 0x01, /* GYRO_CONFIG_STATIC2 */
    IIM42653_REG_I3C_EN_MASK  = 0x1F, /* INTF_CONFIG6 */
};

/* Register bit values / masks - Bank 2 */
enum
{
    IIM42653_REG_ACCEL_AAF_DIS = 0x01, /* ACCEL_CONFIG_STATIC2 */
};

enum
{
    IIM42653_BURST_LEN = 17, /* TEMP(2) + ACCEL(6) + GYRO(6) + TMST(2) + INT_STATUS(1) */
};

/* Write-or-fail macros: return false. IMU_TRY_BANK also restores bank 0, which
 * the rest of the driver assumes on entry. */

#define IMU_TRY(expr)     \
    do {                  \
        if (!(expr)) {    \
            return false; \
        }                 \
    } while (0)

#define IMU_TRY_BANK(expr)              \
    do {                                \
        if (!(expr)) {                  \
            (void)select_bank(self, 0); \
            return false;               \
        }                               \
    } while (0)

/* IIM-42653 SPI protocol (Mode 3): an address byte with bit 7 clear to write
 * and set to read, which is what spi_dev implements. */
#define IIM42653_MAX_SCK_HZ 24000000U /* datasheet: "maximum frequency of SCLK" */

static const int16_t INVALID_RAW = -32768;

/* Microsecond busy-wait using the DWT cycle counter.
 * timestamp_init() must have been called before any driver use. */
static void delay_us(uint32_t us)
{
    const uint32_t start = timestamp_cycles();
    const uint32_t ticks = us * CYCLES_PER_US;
    while ((timestamp_cycles() - start) < ticks) {
        /* busy wait */
    }
}

static int16_t parse_be16(const uint8_t *p) { return (int16_t)((uint16_t)((uint16_t)p[0] << 8U) | p[1]); }

/* 536 Hz: the widest AAF that still rejects rocket vibration at 1 kHz ODR. */
static const iim42653_aaf_bw_t AAF_BW_536 = {12, 144, 8};

static bool iim42653_aaf_bw_is_enabled(const iim42653_aaf_bw_t *aaf) { return aaf->delt != 0; }

iim42653_config_t iim42653_config_rocket_default(void)
{
    iim42653_config_t cfg = {
        .gyro_fsr           = IIM42653_GYRO_FSR_DPS_2000,
        .gyro_odr           = IIM42653_GYRO_ODR_HZ_1000,
        .accel_fsr          = IIM42653_ACCEL_FSR_G_32,
        .accel_odr          = IIM42653_ACCEL_ODR_HZ_1000,
        .gyro_filter_order  = IIM42653_FILTER_ORDER_SECOND,
        .accel_filter_order = IIM42653_FILTER_ORDER_SECOND,
        /* ODR/8 rather than ODR/4: anti-aliasing for the 500 Hz loop at +1.1 ms
         * group delay. Why: docs/design.md#imu-ui-filter-bandwidth */
        .gyro_filter_bw  = IIM42653_FILTER_BW_ODR_DIV_8,
        .accel_filter_bw = IIM42653_FILTER_BW_ODR_DIV_8,
        .temp_filter_bw  = IIM42653_TEMP_FILTER_BW_HZ_40,
        .gyro_aaf        = AAF_BW_536,
        .accel_aaf       = AAF_BW_536,
        /* The board, not the driver, knows how the package is mounted. */
        .axes = AXES_REMAP_UNSET,
    };
    return cfg;
}

static bool select_bank(iim42653_t *self, uint8_t bank)
{
    if (bank == self->current_bank) {
        return true;
    }

    if (!spi_dev_write_reg(&self->dev, IIM42653_REG_REG_BANK_SEL, bank)) {
        return false;
    }

    self->current_bank = bank;
    return true;
}

static bool modify_reg(iim42653_t *self, uint8_t reg, uint8_t clear_mask, uint8_t set_mask)
{
    uint8_t val;
    if (!spi_dev_read_reg(&self->dev, reg, &val)) {
        return false;
    }

    return spi_dev_write_reg(&self->dev, reg, (uint8_t)((val & ~clear_mask) | set_mask));
}

static bool modify_bank_reg(iim42653_t *self, uint8_t bank, uint8_t reg, uint8_t clear_mask, uint8_t set_mask)
{
    if (!select_bank(self, bank)) {
        return false;
    }

    const bool ok = modify_reg(self, reg, clear_mask, set_mask);
    (void)select_bank(self, 0);
    return ok;
}

static float gyro_sensitivity(iim42653_gyro_fsr_t fsr)
{
    static const float table[] = {8.2f, 16.4f, 32.8f, 65.5f, 131.0f, 262.0f, 524.3f, 1048.6f};
    return table[(uint8_t)fsr >> 5U];
}

static float accel_sensitivity(iim42653_accel_fsr_t fsr)
{
    static const float table[] = {1024.0f, 2048.0f, 4096.0f, 8192.0f};
    const unsigned idx         = (unsigned)((uint8_t)fsr >> 5U);
    configASSERT(idx < 4U);
    return (idx < 4U) ? table[idx] : table[0];
}

static void compute_scale_factors(iim42653_t *self)
{
    self->gyro_scale  = DEG2RAD / gyro_sensitivity(self->config.gyro_fsr);
    self->accel_scale = GRAVITY / accel_sensitivity(self->config.accel_fsr);
}

static bool has_invalid(const int16_t data[3])
{
    return data[0] == INVALID_RAW || data[1] == INVALID_RAW || data[2] == INVALID_RAW;
}

/* With invalid-code insertion (INTF_CONFIG0 bit 7 = 0) a valid sample spans -32766..+32767. */
static bool at_full_scale(int16_t v) { return v >= 32767 || v <= -32766; }

static void convert_inertial(const iim42653_t *self, const int16_t accel[3], const int16_t gyro[3],
                             iim42653_sample_t *sample)
{
    for (int i = 0; i < 3; ++i) {
        sample->accel_raw_mps2[i] = (float)accel[i] * self->accel_scale;
        sample->gyro_raw_rads[i]  = (float)gyro[i] * self->gyro_scale;
    }

    axes_remap_apply(&self->config.axes, sample->accel_raw_mps2, sample->accel_mps2);
    axes_remap_apply(&self->config.axes, sample->gyro_raw_rads, sample->gyro_rads);
}

static bool configure_interface(iim42653_t *self)
{
    /* Clear INT_ASYNC_RESET (bit 4) in INT_CONFIG1. */
    IMU_TRY(modify_reg(self, IIM42653_REG_INT_CONFIG1, IIM42653_REG_INT_ASYNC_RESET_BIT, 0x00U));

    /* Big-endian, FIFO byte count, SPI 4-wire, disable I2C/I3C. */
    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_INTF_CONFIG0, IIM42653_REG_INTF0_BIGENDIAN_SPI_ONLY));

    /* Clock source: PLL auto-select (CLKSEL = 01). */
    IMU_TRY(
        modify_reg(self, IIM42653_REG_INTF_CONFIG1, IIM42653_REG_CLKSEL_MASK, IIM42653_REG_CLKSEL_PLL_AUTO));

    /* SPI slew rate. */
    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_DRIVE_CONFIG, IIM42653_REG_SPI_SLEW_DEFAULT));

    /* Disable I3C, keep reserved bit 6. */
    IMU_TRY(modify_bank_reg(self, 1U, IIM42653_REG_INTF_CONFIG6, IIM42653_REG_I3C_EN_MASK, 0x00U));

    return true;
}

bool iim42653_reset(iim42653_t *self, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    spi_dev_init(&self->dev, spi, cs_port, cs_pin, IIM42653_MAX_SCK_HZ);
    self->current_bank = 0U;
    self->initialized  = false;
    self->configured   = false;

    /* An MCU-only reset can leave the IMU in another bank, where 0x11 is a
     * factory notch trim instead of DEVICE_CONFIG. REG_BANK_SEL is in every bank. */
    return spi_dev_write_reg(&self->dev, IIM42653_REG_REG_BANK_SEL, 0U) &&
           spi_dev_write_reg(&self->dev, IIM42653_REG_DEVICE_CONFIG, IIM42653_REG_SOFT_RESET_EN);
}

bool iim42653_init(iim42653_t *self, SPI_HandleTypeDef *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin)
{
    if (!iim42653_reset(self, spi, cs_port, cs_pin)) return false;
    vTaskDelay(pdMS_TO_TICKS(IIM42653_SOFT_RESET_MS));
    return iim42653_init_after_reset(self);
}

bool iim42653_init_after_reset(iim42653_t *self)
{
    uint8_t who;
    if (!spi_dev_read_reg(&self->dev, IIM42653_REG_WHO_AM_I, &who) || who != IIM42653_REG_WHO_AM_I_VALUE) {
        return false;
    }

    if (!configure_interface(self)) {
        return false;
    }

    self->initialized = true;
    return true;
}

static bool configure_odr_fsr(iim42653_t *self, const iim42653_config_t *cfg)
{
    const uint8_t gyro_config = (uint8_t)((uint8_t)cfg->gyro_fsr | (uint8_t)cfg->gyro_odr);
    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_GYRO_CONFIG0, gyro_config));

    const uint8_t accel_config = (uint8_t)((uint8_t)cfg->accel_fsr | (uint8_t)cfg->accel_odr);
    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_ACCEL_CONFIG0, accel_config));

    return true;
}

static bool configure_ui_filters(iim42653_t *self, const iim42653_config_t *cfg)
{
    IMU_TRY(modify_reg(
        self, IIM42653_REG_GYRO_CONFIG1, IIM42653_REG_GYRO_CFG1_FILTER_MASK,
        (uint8_t)(((uint8_t)cfg->temp_filter_bw << 5U) | ((uint8_t)cfg->gyro_filter_order << 2U))));

    IMU_TRY(modify_reg(self, IIM42653_REG_ACCEL_CONFIG1, IIM42653_REG_ACCEL_CFG1_FILT_ORD_MASK,
                       (uint8_t)((uint8_t)cfg->accel_filter_order << 3U)));

    const uint8_t filter_bw = (uint8_t)(((uint8_t)cfg->accel_filter_bw << 4U) | (uint8_t)cfg->gyro_filter_bw);
    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_GYRO_ACCEL_CONFIG0, filter_bw));

    return true;
}

static bool configure_aaf(iim42653_t *self, const iim42653_config_t *cfg)
{
    /* Gyro AAF - Bank 1 */
    IMU_TRY(select_bank(self, 1U));

    if (iim42653_aaf_bw_is_enabled(&cfg->gyro_aaf)) {
        IMU_TRY_BANK(spi_dev_write_reg(&self->dev, IIM42653_REG_GYRO_CONFIG_STATIC3,
                                       (uint8_t)(cfg->gyro_aaf.delt & 0x3FU)));
        IMU_TRY_BANK(spi_dev_write_reg(&self->dev, IIM42653_REG_GYRO_CONFIG_STATIC4,
                                       (uint8_t)(cfg->gyro_aaf.deltsqr & 0xFFU)));
        IMU_TRY_BANK(spi_dev_write_reg(
            &self->dev, IIM42653_REG_GYRO_CONFIG_STATIC5,
            (uint8_t)((cfg->gyro_aaf.bitshift << 4U) | ((cfg->gyro_aaf.deltsqr >> 8U) & 0x0FU))));
        IMU_TRY_BANK(modify_reg(self, IIM42653_REG_GYRO_CONFIG_STATIC2, IIM42653_REG_GYRO_AAF_DIS, 0x00U));
    } else {
        IMU_TRY_BANK(modify_reg(self, IIM42653_REG_GYRO_CONFIG_STATIC2, 0x00U, IIM42653_REG_GYRO_AAF_DIS));
    }
    (void)select_bank(self, 0);

    /* Accel AAF - Bank 2 */
    IMU_TRY(select_bank(self, 2U));

    if (iim42653_aaf_bw_is_enabled(&cfg->accel_aaf)) {
        IMU_TRY_BANK(spi_dev_write_reg(&self->dev, IIM42653_REG_ACCEL_CONFIG_STATIC2,
                                       (uint8_t)((cfg->accel_aaf.delt & 0x3FU) << 1U)));
        IMU_TRY_BANK(spi_dev_write_reg(&self->dev, IIM42653_REG_ACCEL_CONFIG_STATIC3,
                                       (uint8_t)(cfg->accel_aaf.deltsqr & 0xFFU)));
        IMU_TRY_BANK(spi_dev_write_reg(
            &self->dev, IIM42653_REG_ACCEL_CONFIG_STATIC4,
            (uint8_t)((cfg->accel_aaf.bitshift << 4U) | ((cfg->accel_aaf.deltsqr >> 8U) & 0x0FU))));
    } else {
        IMU_TRY_BANK(modify_reg(self, IIM42653_REG_ACCEL_CONFIG_STATIC2, 0x00U, IIM42653_REG_ACCEL_AAF_DIS));
    }
    (void)select_bank(self, 0);

    return true;
}

bool iim42653_configure(iim42653_t *self, const iim42653_config_t *cfg)
{
    if (!self->initialized) {
        return false;
    }

    if (!axes_remap_is_rotation(&cfg->axes)) {
        return false;
    }

    self->config = *cfg;
    compute_scale_factors(self);

    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_PWR_MGMT0, IIM42653_REG_PWR_OFF));
    delay_us(300U);

    if (!configure_odr_fsr(self, cfg)) return false;
    if (!configure_ui_filters(self, cfg)) return false;
    if (!configure_aaf(self, cfg)) return false;
    /* The notch coefficients are factory-trimmed per axis to each sense resonance; only enable the filter. */
    IMU_TRY(modify_bank_reg(self, 1U, IIM42653_REG_GYRO_CONFIG_STATIC2, IIM42653_REG_GYRO_NF_DIS, 0x00U));
    /* Samples are read from the data registers; a bypassed FIFO cannot fill and raise the overflow IRQ. */
    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_FIFO_CONFIG, IIM42653_REG_FIFO_BYPASS));
    /* DATA_RDY must clear on the status read: the burst reads the data registers before INT_STATUS. */
    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_INT_CONFIG, IIM42653_REG_INT_ACTIVE_HIGH_PP_PULSE));
    IMU_TRY(
        spi_dev_write_reg(&self->dev, IIM42653_REG_INT_CONFIG0, IIM42653_REG_INT_CFG0_DRDY_CLEAR_ON_STATUS));
    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_INT_SOURCE0, IIM42653_REG_UI_DRDY_INT1_EN));

    IMU_TRY(spi_dev_write_reg(&self->dev, IIM42653_REG_PWR_MGMT0, IIM42653_REG_PWR_GYRO_ACCEL_LN));

    self->configured = true;
    return true;
}

bool iim42653_read(iim42653_t *self, iim42653_sample_t *sample)
{
    /* Without cfg.axes installed there is no body frame to report a sample in,
     * and a zeroed remap would answer with a plausible-looking {0,0,0}. */
    if (!self->configured) {
        return false;
    }

    uint8_t buf[IIM42653_BURST_LEN];
    if (!spi_dev_read_regs(&self->dev, IIM42653_REG_TEMP_DATA1, buf, IIM42653_BURST_LEN)) {
        return false;
    }

    const int16_t raw_accel[3] = {parse_be16(&buf[2]), parse_be16(&buf[4]), parse_be16(&buf[6])};
    const int16_t raw_gyro[3]  = {parse_be16(&buf[8]), parse_be16(&buf[10]), parse_be16(&buf[12])};

    if ((buf[16] & IIM42653_REG_DATA_RDY_INT) == 0U) {
        return false; /* no new sample: the IMU has stalled or reset */
    }

    if (has_invalid(raw_accel) || has_invalid(raw_gyro)) {
        return false;
    }

    convert_inertial(self, raw_accel, raw_gyro, sample);
    sample->accel_clipped =
        at_full_scale(raw_accel[0]) || at_full_scale(raw_accel[1]) || at_full_scale(raw_accel[2]);
    for (int i = 0; i < 3; ++i) sample->gyro_clipped[i] = at_full_scale(raw_gyro[i]);

    return true;
}

#undef IMU_TRY
#undef IMU_TRY_BANK
