#include "tasks/sd_log_task.h"

#include "main.h"
#include "fatfs.h"
#include "FreeRTOS.h"
#include "task.h"
#include "message_buffer.h"
#include "cmsis_os2.h"
#include "utils/attributes.h"
#include "utils/boot_id.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define LOG_QUEUE_RECORDS  64u /* ~0.5 s at the flight log rate */
#define LOG_PREALLOC_BYTES (32u * 1024u * 1024u)
#define LOG_SECTOR         512u
/* Multi-sector writes: each SD command pays the card's busy time, so fewer and larger is cheaper. */
#define LOG_WRITE_BYTES   (16u * LOG_SECTOR)
#define LOG_WBUF_BYTES    (LOG_WRITE_BYTES + LOG_SECTOR)
#define LOG_SYNC_MS       400u
#define LOG_IDLE_FLUSH_MS 1000u
#define LOG_FAIL_BLINK_MS 100u

_Static_assert(LOG_WBUF_BYTES >= LOG_WRITE_BYTES + sizeof(log_record_t), "write buffer too small");

static StaticMessageBuffer_t s_queue_ctrl;
static uint8_t s_queue_storage[LOG_QUEUE_RECORDS * (sizeof(log_record_t) + sizeof(size_t)) + 1u];
/* Single writer (flight task), single reader (this task): what a message buffer requires. */
static MessageBufferHandle_t volatile s_queue;

static uint32_t s_seq;
static uint32_t s_boot_id; /* 0 until the first record */
static volatile uint32_t s_dropped;
static volatile uint32_t s_errors;

/* Published with release order, so readers see the name and result written first. */
static sd_log_state_t s_state;
static char s_filename[16];
static FRESULT s_fresult;

/* SDMMC1 IDMA cannot reach DTCM, so FatFs windows and the write buffer live in AXI SRAM. */
static FATFS s_fs ATTR_SECTION(".dma_buf") ATTR_ALIGNED(32);
static FIL s_file ATTR_SECTION(".dma_buf") ATTR_ALIGNED(32);
static uint8_t s_wbuf[LOG_WBUF_BYTES] ATTR_SECTION(".dma_buf") ATTR_ALIGNED(32);

void log_publish(log_record_t *r)
{
    r->log_dropped = s_dropped;
    r->log_errors  = s_errors;
    if (s_boot_id == 0u) s_boot_id = boot_id_generate();
    log_record_seal(r, s_seq++, s_boot_id);

    MessageBufferHandle_t q = s_queue;
    if (q == NULL || xMessageBufferSend(q, r, sizeof *r, 0) != sizeof *r) s_dropped++;
}

void log_stats(uint32_t *dropped, uint32_t *errors)
{
    *dropped = s_dropped;
    *errors  = s_errors;
}

sd_log_state_t sd_log_state(void) { return __atomic_load_n(&s_state, __ATOMIC_ACQUIRE); }

const char *sd_log_filename(void) { return s_filename; }

const char *sd_log_error(void)
{
    static const char *const names[] = {
        "FR_OK",
        "FR_DISK_ERR",
        "FR_INT_ERR",
        "FR_NOT_READY",
        "FR_NO_FILE",
        "FR_NO_PATH",
        "FR_INVALID_NAME",
        "FR_DENIED",
        "FR_EXIST",
        "FR_INVALID_OBJECT",
        "FR_WRITE_PROTECTED",
        "FR_INVALID_DRIVE",
        "FR_NOT_ENABLED",
        "FR_NO_FILESYSTEM",
        "FR_MKFS_ABORTED",
        "FR_TIMEOUT",
        "FR_LOCKED",
        "FR_NOT_ENOUGH_CORE",
        "FR_TOO_MANY_OPEN_FILES",
        "FR_INVALID_PARAMETER",
    };
    switch (s_fresult) {
        case FR_NOT_READY:     return "NO_CARD";
        case FR_NO_FILESYSTEM: return "NOT_FAT32";
        /* next_log_number's LOG_999 limit, or FatFs: the root directory is full */
        case FR_DENIED: return "CARD_FULL (delete old logs)";
        default:        break;
    }
    const FRESULT r = s_fresult;
    return (unsigned)r < sizeof names / sizeof names[0] ? names[r] : "FR_?";
}

static void write_failed(void) { s_errors++; }

/* Write len bytes from the front of s_wbuf and keep the rest. */
static size_t write_front(size_t fill, size_t len)
{
    UINT bw = 0;
    if (f_write(&s_file, s_wbuf, (UINT)len, &bw) != FR_OK || bw != len) write_failed();
    memmove(s_wbuf, s_wbuf + len, fill - len);
    return fill - len;
}

#define LOG_NUM_MAX 999u

/* One past the highest existing log number, so the highest number is always the latest run;
 * FR_DENIED once LOG_999.BIN exists. */
static FRESULT next_log_number(unsigned *out)
{
    DIR dir;
    FRESULT res = f_opendir(&dir, SDPath);
    if (res != FR_OK) return res;
    unsigned highest = 0u;
    FILINFO fno;
    while ((res = f_readdir(&dir, &fno)) == FR_OK && fno.fname[0] != '\0') {
        const unsigned n = log_file_number(fno.fname);
        if (n > highest) highest = n;
    }
    (void)f_closedir(&dir);
    if (res != FR_OK) return res;
    if (highest >= LOG_NUM_MAX) return FR_DENIED;
    *out = highest + 1u;
    return FR_OK;
}

/* Publish the failure and blink LD2 fast forever: the log cannot start. */
static void halt_failed(sd_log_state_t state, FRESULT res)
{
    s_fresult = res;
    __atomic_store_n(&s_state, state, __ATOMIC_RELEASE);
    for (;;) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        osDelay(LOG_FAIL_BLINK_MS);
    }
}

/* SD card logging task. LED codes: docs/pad_checklist.md. */
void StartSDTask(void *argument)
{
    (void)argument;
    s_queue = xMessageBufferCreateStatic(sizeof s_queue_storage, s_queue_storage, &s_queue_ctrl);

    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
    osDelay(2000);

    FRESULT res = f_mount(&s_fs, SDPath, 1);
    if (res != FR_OK) halt_failed(SD_LOG_MOUNT_FAILED, res);

    unsigned log_num = 0u;
    res              = next_log_number(&log_num);
    if (res != FR_OK) halt_failed(SD_LOG_OPEN_FAILED, res);

    char filename[sizeof s_filename];
    snprintf(filename, sizeof filename, "LOG_%03u.BIN", log_num);
    /* Never truncate an existing log. */
    res = f_open(&s_file, filename, FA_WRITE | FA_CREATE_NEW);
    if (res != FR_OK) halt_failed(SD_LOG_OPEN_FAILED, res);
    /* Contiguous clusters up front: no FAT updates mid-flight. The decoder stops at
     * the never-written tail. Without enough contiguous space, log unallocated. */
    (void)f_expand(&s_file, LOG_PREALLOC_BYTES, 1);
    memcpy(s_filename, filename, sizeof s_filename);
    __atomic_store_n(&s_state, SD_LOG_RUNNING, __ATOMIC_RELEASE);
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

    size_t fill         = 0;
    uint32_t last_sync  = osKernelGetTickCount();
    uint32_t last_write = last_sync;
    bool dirty          = false;

    for (;;) {
        log_record_t r;
        size_t n = xMessageBufferReceive(s_queue, &r, sizeof r, pdMS_TO_TICKS(LOG_IDLE_FLUSH_MS));
        if (n == sizeof r) {
            memcpy(s_wbuf + fill, &r, sizeof r);
            fill += sizeof r;
        }

        /* Whole sectors once a write's worth has gathered, or at the sync interval at the slow pad rate;
         * everything once records stop (end of mission). */
        const uint32_t now = osKernelGetTickCount();
        if (fill >= LOG_WRITE_BYTES || (fill >= LOG_SECTOR && now - last_write >= LOG_SYNC_MS)) {
            fill       = write_front(fill, fill - fill % LOG_SECTOR);
            dirty      = true;
            last_write = now;
        } else if (n == 0 && fill > 0) {
            fill       = write_front(fill, fill);
            dirty      = true;
            last_write = now;
        }

        if (dirty && (now - last_sync >= LOG_SYNC_MS || n == 0)) {
            if (f_sync(&s_file) != FR_OK) write_failed();
            last_sync = now;
            dirty     = false;
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        }
    }
}
