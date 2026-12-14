/* SD-card flight log: the flight task publishes records, the SD task writes them. */
#pragma once

#include <stdint.h>

#include "log/log_record.h"

typedef enum
{
    SD_LOG_MOUNTING = 0, /* card not mounted yet */
    SD_LOG_RUNNING,      /* log file open, records are written */
    SD_LOG_MOUNT_FAILED, /* no log this run */
    SD_LOG_OPEN_FAILED,  /* no log this run */
} sd_log_state_t;

/* Stamp the drop/error counters, seal and queue r without blocking; a full queue drops it. */
void log_publish(log_record_t *r);

/* Records lost to a full queue, and SD write/sync failures, so far. */
void log_stats(uint32_t *dropped, uint32_t *errors);

/* Where the SD task is; safe from any task. */
sd_log_state_t sd_log_state(void);

/* Log file name; meaningful once sd_log_state() is SD_LOG_RUNNING. */
const char *sd_log_filename(void);

/* Why the mount or open failed: NO_CARD, NOT_FAT32, CARD_FULL (delete old logs), else the FatFs result
 * name; "FR_OK" otherwise. */
const char *sd_log_error(void);

/* FreeRTOS task entry (registered via osThreadNew in freertos.c). */
void StartSDTask(void *argument);
