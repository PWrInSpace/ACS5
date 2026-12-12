// Log record sealing and CRC; with "write <file>" also emits a sample log for the decoder test.
#include <stdio.h>
#include <string.h>

#include "test_assert.h"

#include "log/log_record.h"

#define RAMP3(v, base) ((v)[0] = (base), (v)[1] = (base) + 1.0f, (v)[2] = (base) + 2.0f)

/* Every field distinct and exactly representable; check_decode_log.py asserts the same values. */
static log_record_t sample(uint32_t i)
{
    log_record_t r;
    memset(&r, 0, sizeof r);
    r.tick_ms        = 1000u + 8u * i;
    r.flight_state   = 2;
    r.ctrl_phase     = 3;
    r.ctrl_arm       = 2;
    r.flags          = LOG_FLAG_GNSS_FIX | LOG_FLAG_RATE_FRESH | LOG_FLAG_LOCK_OPEN |
                       (i > 0 ? LOG_FLAG_LAUNCH_CONFIRMED : 0u);
    r.pos_m[0]       = -1.5f;
    r.pos_m[1]       = 2.5f;
    r.pos_m[2]       = 100.0f + (float)i;
    RAMP3(r.vel_mps, 10.5f);
    RAMP3(r.acc_mps2, 20.5f);
    r.eul_rad[0]     = 0.25f;
    r.eul_rad[1]     = -0.125f;
    r.eul_rad[2]     = 0.5f;
    r.roll_twist_rad = 0.375f;
    RAMP3(r.ang_vel_rads, 30.5f);
    RAMP3(r.accel_raw_mps2, 40.5f);
    RAMP3(r.gyro_raw_rads, 50.5f);
    RAMP3(r.mag_raw_ut, 60.5f);
    r.baro_alt_m     = 70.5f;
    r.baro_press_pa  = 71.5f;
    r.baro_temp_c    = 72.5f;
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
    r.gnss_num_sv    = 9u;
    r.false_launch_count = 1u;
    RAMP3(r.gnss_ned_m, 80.5f);
    RAMP3(r.gnss_vel_ned_mps, 90.5f);
    r.gnss_lat_1e7   = 521234567;
    r.gnss_lon_1e7   = 170000001;
    r.gnss_h_msl_mm  = 123456;
    r.gyro_bias_n    = 12345u;
    r.log_dropped    = 0u;
    r.log_errors     = 4u;
    r.spi_errors     = 3u + i;
    r.gnss_errors    = 70000u;
    return r;
}

static void test_crc32_check_value(void)
{
    CHECK(log_crc32("123456789", 9) == 0xCBF43926u);
}

static void test_sealed_record_is_valid(void)
{
    log_record_t r = sample(0);
    log_record_seal(&r, 7u);
    CHECK(r.magic == LOG_RECORD_MAGIC && r.seq == 7u && r.size == sizeof r);
    CHECK(log_record_valid(&r));
}

static void test_any_flipped_bit_is_caught(void)
{
    log_record_t r = sample(1);
    log_record_seal(&r, 1u);
    unsigned char *b = (unsigned char *)&r;
    for (size_t i = 0; i < sizeof r; i++) {
        b[i] ^= 0x10u;
        CHECK(!log_record_valid(&r));
        b[i] ^= 0x10u;
    }
    CHECK(log_record_valid(&r));
}

/* Three records with seq 0, 1, 3 (one dropped), then 1 KiB of zeros as a preallocated tail. */
static int write_sample(const char *path)
{
    FILE *f = fopen(path, "wb");
    if (!f) return 1;
    const uint32_t seqs[3] = {0u, 1u, 3u};
    for (uint32_t i = 0; i < 3; i++) {
        log_record_t r = sample(i);
        r.log_dropped = (i == 2) ? 1u : 0u;
        log_record_seal(&r, seqs[i]);
        fwrite(&r, sizeof r, 1, f);
    }
    static const unsigned char zeros[1024];
    fwrite(zeros, 1, sizeof zeros, f);
    return fclose(f) == 0 ? 0 : 1;
}

int main(int argc, char **argv)
{
    if (argc == 3 && strcmp(argv[1], "write") == 0)
        return write_sample(argv[2]);
    test_crc32_check_value();
    test_sealed_record_is_valid();
    test_any_flipped_bit_is_caught();
    return test_report("log_record");
}
