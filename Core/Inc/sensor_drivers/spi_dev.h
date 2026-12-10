#pragma once

#include "main.h" // STM32 HAL types: GPIO_TypeDef, SPI_HandleTypeDef
#include "spi.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Longest burst on the bus (IMU); transfer buffers hold this plus the address byte. */
#define SPI_DEV_MAX_BURST 17U

/* One software-CS slave on the shared hspi2. Only the flight task drives the bus, so
 * there is no lock; the SCK divider is per device and reapplied on every transfer. */
typedef struct
{
    SPI_HandleTypeDef *spi;
    GPIO_TypeDef      *cs_port;
    uint16_t           cs_pin;
    uint32_t           baud;    /* CFG1.MBR field, derived from max_sck_hz */
    uint32_t           errors;  /* transfers the HAL did not complete; spi_dev_init keeps it */
} spi_dev_t;

/* Bind a slave with datasheet SCK limit max_sck_hz, checked against the live SPI
 * kernel clock; leaves CS deasserted. */
void spi_dev_init(spi_dev_t *dev, SPI_HandleTypeDef *spi,
                  GPIO_TypeDef *cs_port, uint16_t cs_pin, uint32_t max_sck_hz);

/* Register access for parts that take an address byte with bit 7 selecting
 * read: IIM-42653 and MMC5983MA both use this convention. */
bool spi_dev_write_reg(spi_dev_t *dev, uint8_t reg, uint8_t val);
bool spi_dev_read_reg(spi_dev_t *dev, uint8_t reg, uint8_t *val);

/* Fails rather than truncating when len exceeds SPI_DEV_MAX_BURST. */
bool spi_dev_read_regs(spi_dev_t *dev, uint8_t reg, uint8_t *buf, size_t len);

/* Command parts without an address phase (MS5611): send cmd, then read len bytes
 * under one CS assertion; len == 0 sends the command alone. */
bool spi_dev_cmd_read(spi_dev_t *dev, uint8_t cmd, uint8_t *rx, size_t len);
