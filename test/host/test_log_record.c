/* Log record sealing and CRC; "write <file>" emits a sample log and "names <file>" the enum names
 * for the decoder test. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "test_assert.h"

#include "control/att_ctrl.h"
#include "flight/arming.h"
#include "flight/flight_sm.h"
#include "log/log_record.h"

#define BOOT_ID       0xB0070001u
#define OLDER_BOOT_ID 0xB0070002u

#define RAMP3(v, base) ((v)[0] = (base), (v)[1] = (base) + 1.0f, (v)[2] = (base) + 2.0f)

/* Every field distinct and exactly representable; check_decode_log.py asserts the same values. */
static log_record_t sample(uint32_t i)
{
    log_record_t r;
    memset(&r, 0, sizeof r);
    r.tick_ms      = 1000u + 8u * i;
    r.flight_state = FLIGHT_STATE_FREE_FLIGHT;
    r.ctrl_phase   = ATT_CTRL_HOLD;
    r.ctrl_arm     = CTRL_ARM_SPENT;
    r.flags        = LOG_FLAG_GNSS_FIX | LOG_FLAG_RATE_FRESH | LOG_FLAG_LOCK_OPEN |
              (i > 0 ? LOG_FLAG_LAUNCH_CONFIRMED : 0u);
    r.pos_m[0] = -1.5f;
    r.pos_m[1] = 2.5f;
    r.pos_m[2] = 100.0f + (float)i;
    RAMP3(r.vel_mps, 10.5f);
    RAMP3(r.acc_mps2, 20.5f);
    r.q[0] = cosf(0.25f); /* 0.5 rad about body Z */
    r.q[3] = sinf(0.25f);
    RAMP3(r.ang_vel_rads, 30.5f);
    RAMP3(r.accel_raw_mps2, 40.5f);
    RAMP3(r.gyro_raw_rads, 50.5f);
    RAMP3(r.mag_raw_ut, 60.5f);
    r.baro_alt_m            = 70.5f;
    r.baro_press_pa         = 71.5f;
    r.baro_temp_c           = 72.5f;
    r.ctrl_tilt_sp_rad[0]   = 0.125f;
    r.ctrl_tilt_sp_rad[1]   = -0.0625f;
    r.ctrl_tilt_meas_rad[0] = 0.25f;
    r.ctrl_tilt_meas_rad[1] = -0.375f;
    r.ctrl_rate_sp_rads[0]  = 0.5f;
    r.ctrl_rate_sp_rads[1]  = -0.75f;
    r.ctrl_rate_sp_rads[2]  = 1.25f;
    r.ctrl_fin_cmd_rad[0]   = 0.03125f;
    r.ctrl_fin_cmd_rad[1]   = -0.046875f;
    r.ctrl_fin_cmd_rad[2]   = 0.0625f;
    r.ctrl_fin_cmd_rad[3]   = -0.09375f;
    r.ctrl_fin_us[0]        = (uint16_t)(1500u + i);
    r.ctrl_fin_us[1]        = 1400u;
    r.ctrl_fin_us[2]        = 1600u;
    r.ctrl_fin_us[3]        = 1550u;
    r.qbar_pa               = 12345.5f;
    r.gnss_num_sv           = 9u;
    r.false_launch_count    = 1u;
    RAMP3(r.gnss_ned_m, 80.5f);
    RAMP3(r.gnss_vel_ned_mps, 90.5f);
    r.gnss_lat_1e7  = 521234567;
    r.gnss_lon_1e7  = 170000001;
    r.gnss_h_msl_mm = 123456;
    r.gyro_bias_n   = 12345u;
    r.log_dropped   = 0u;
    r.log_errors    = 4u;
    r.spi_errors    = 3u + i;
    r.gnss_errors   = 70000u;
    return r;
}

/* What the decoder accepts: magic, version, size and CRC all match. */
static bool log_record_valid(const log_record_t *r)
{
    return r->magic == LOG_RECORD_MAGIC && r->version == LOG_RECORD_VERSION && r->size == sizeof *r &&
           r->crc32 == log_crc32(r, offsetof(log_record_t, crc32));
}

static void test_crc32_check_value(void) { CHECK(log_crc32("123456789", 9) == 0xCBF43926u); }

static void test_sealed_record_is_valid(void)
{
    log_record_t r = sample(0);
    log_record_seal(&r, 7u, BOOT_ID);
    CHECK(r.magic == LOG_RECORD_MAGIC && r.seq == 7u && r.boot_id == BOOT_ID && r.size == sizeof r);
    CHECK(log_record_valid(&r));
}

static void test_any_flipped_bit_is_caught(void)
{
    log_record_t r = sample(1);
    log_record_seal(&r, 1u, BOOT_ID);
    unsigned char *b = (unsigned char *)&r;
    for (size_t i = 0; i < sizeof r; i++) {
        b[i] ^= 0x10u;
        CHECK(!log_record_valid(&r));
        b[i] ^= 0x10u;
    }
    CHECK(log_record_valid(&r));
}

static void test_log_file_number(void)
{
    CHECK(log_file_number("LOG_001.BIN") == 1u);
    CHECK(log_file_number("LOG_999.BIN") == 999u);
    CHECK(log_file_number("LOG_01.BIN") == 0u);
    CHECK(log_file_number("LOG_0011.BIN") == 0u);
    CHECK(log_file_number("LOG_00A.BIN") == 0u);
    CHECK(log_file_number("LOG_001.TXT") == 0u);
    CHECK(log_file_number("DATA_001.BIN") == 0u);
}

/* Three records with seq 0, 1, 3 (one dropped), two records of an older boot left on the card,
 * then 1 KiB of zeros as a preallocated tail. */
static int write_sample(const char *path)
{
    FILE *f = fopen(path, "wb");
    if (!f) return 1;
    const uint32_t seqs[3] = {0u, 1u, 3u};
    for (uint32_t i = 0; i < 3; i++) {
        log_record_t r = sample(i);
        r.log_dropped  = (i == 2) ? 1u : 0u;
        log_record_seal(&r, seqs[i], BOOT_ID);
        fwrite(&r, sizeof r, 1, f);
    }
    for (uint32_t i = 0; i < 2; i++) {
        log_record_t r = sample(i);
        log_record_seal(&r, 4u + i, OLDER_BOOT_ID);
        fwrite(&r, sizeof r, 1, f);
    }
    static const unsigned char zeros[1024];
    fwrite(zeros, 1, sizeof zeros, f);
    return fclose(f) == 0 ? 0 : 1;
}

/* One "<table> <value> <name>" line per value of each logged enum, up to its first UNKNOWN. */
static int write_names(const char *path)
{
    FILE *f = fopen(path, "w");
    if (!f) return 1;
    for (int v = 0; strcmp(flight_state_name((flight_state_t)v), "UNKNOWN") != 0; v++)
        fprintf(f, "state %d %s\n", v, flight_state_name((flight_state_t)v));
    for (int v = 0; strcmp(att_ctrl_phase_name((att_ctrl_phase_t)v), "UNKNOWN") != 0; v++)
        fprintf(f, "ctrl_phase %d %s\n", v, att_ctrl_phase_name((att_ctrl_phase_t)v));
    for (int v = 0; strcmp(ctrl_arm_state_name((ctrl_arm_state_t)v), "UNKNOWN") != 0; v++)
        fprintf(f, "ctrl_arm %d %s\n", v, ctrl_arm_state_name((ctrl_arm_state_t)v));
    return fclose(f) == 0 ? 0 : 1;
}

int main(int argc, char **argv)
{
    if (argc == 3 && strcmp(argv[1], "write") == 0) return write_sample(argv[2]);
    if (argc == 3 && strcmp(argv[1], "names") == 0) return write_names(argv[2]);
    test_crc32_check_value();
    test_sealed_record_is_valid();
    test_any_flipped_bit_is_caught();
    test_log_file_number();
    return test_report("log_record");
}
