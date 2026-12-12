/* Binary flight-log record: one per log tick, little-endian, CRC-protected.
 * Layout is mirrored by tools/decode_log.py and described in docs/log_format.md. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LOG_RECORD_MAGIC   0x474C3541u   /* "A5LG" read as bytes */
#define LOG_RECORD_VERSION 5u

/* log_record_t.flags */
#define LOG_FLAG_GNSS_FIX         (1u << 0)
#define LOG_FLAG_ACCEL_CLIPPED    (1u << 1)
#define LOG_FLAG_GYRO_CLIPPED_X   (1u << 2)   /* chip axes, before the board remap */
#define LOG_FLAG_GYRO_CLIPPED_Y   (1u << 3)
#define LOG_FLAG_GYRO_CLIPPED_Z   (1u << 4)
#define LOG_FLAG_RATE_FRESH       (1u << 5)
#define LOG_FLAG_LOCK_OPEN        (1u << 6)   /* canard lock commanded open */
#define LOG_FLAG_LAUNCH_CONFIRMED (1u << 7)   /* flight_sm_t.launch_confirmed */

typedef struct __attribute__((packed))
{
    uint32_t magic;
    uint16_t version;
    uint16_t size;              /* sizeof(log_record_t) */
    uint32_t seq;               /* consecutive per record published, dropped ones included */
    uint32_t boot_id;           /* random per boot: tells this run's records from older ones */
    uint32_t tick_ms;

    uint8_t  flight_state;
    uint8_t  ctrl_phase;        /* att_ctrl_phase_t */
    uint8_t  ctrl_arm;
    uint8_t  flags;             /* LOG_FLAG_* */

    float    pos_m[3];          /* world, pad origin */
    float    vel_mps[3];
    float    acc_mps2[3];       /* world, gravity removed */
    float    q[4];              /* attitude, body -> world, (w, x, y, z) */
    float    ang_vel_rads[3];   /* body, gyro bias removed */
    float    accel_raw_mps2[3]; /* chip axes, before the board remap */
    float    gyro_raw_rads[3];
    float    mag_raw_ut[3];
    float    baro_alt_m;        /* above the pad datum */
    float    baro_press_pa;
    float    baro_temp_c;
    float    ctrl_tilt_sp_rad[2];   /* tilt vector, world (x, y): control/tilt_setpoint.h */
    float    ctrl_tilt_meas_rad[2]; /* measured tilt vector */
    float    ctrl_rate_sp_rads[3];  /* body X, Y, Z rate setpoints */
    float    ctrl_fin_cmd_rad[4];   /* canard i deflection after the controller slew limit */
    uint16_t ctrl_fin_us[4];        /* canard i pulse after the servo slew limit */
    float    qbar_pa;               /* dynamic pressure fed to the controller; 0 = unknown */
    uint8_t  gnss_num_sv;
    uint8_t  false_launch_count;
    float    gnss_ned_m[3];     /* Down positive */
    float    gnss_vel_ned_mps[3];
    int32_t  gnss_lat_1e7;
    int32_t  gnss_lon_1e7;
    int32_t  gnss_h_msl_mm;
    uint32_t gyro_bias_n;       /* pad samples behind the gyro bias */
    uint32_t log_dropped;       /* records lost to a full queue so far */
    uint32_t log_errors;        /* SD write/sync failures so far */
    uint32_t spi_errors;        /* sensor-bus transfers the HAL failed, all devices, so far */
    uint32_t gnss_errors;       /* GNSS bring-up failures, silence re-inits, UART errors so far */

    uint32_t crc32;             /* CRC-32 (zlib) over every byte before this field */
} log_record_t;

/* tools/decode_log.py hard-codes this size; change both together. */
_Static_assert(sizeof(log_record_t) == 254, "log_record_t layout changed");

/* CRC-32 as computed by zlib.crc32 (reflected, poly 0xEDB88320). Not reentrant on first call. */
uint32_t log_crc32(const void *data, size_t len);

/* Fill magic, version, size, seq and boot_id, then the CRC over the finished record. */
void log_record_seal(log_record_t *r, uint32_t seq, uint32_t boot_id);

/* N of a log file name LOG_NNN.BIN; 0 for any other name. */
unsigned log_file_number(const char *name);

/* True when magic, version, size and CRC all match. */
bool log_record_valid(const log_record_t *r);
