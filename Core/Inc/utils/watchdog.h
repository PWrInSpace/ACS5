/* Independent watchdog (IWDG1, LSI clock): resets the MCU unless kicked within its timeout. */
#pragma once

#include <stdint.h>

/* Start the watchdog; it cannot be stopped until the next reset. timeout_ms at most 4095. */
void watchdog_start(uint32_t timeout_ms);

void watchdog_kick(void);
