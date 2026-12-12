#include "tasks/flight_task.h"
#include "sensor_drivers/baro/ms5611.h"
#include "sensor_drivers/imu/iim42653.h"
#include "sensor_drivers/mag/mmc5983ma.h"
#include "filter/attitude.h"
#include "control/att_ctrl.h"
#include "control/axes.h"
#include "control/mixer_x.h"
#include "utils/control_rate.h"
#include "flight/flight_core.h"
#include "flight/flight_sm.h"
#include "flight/arming.h"
#include "sensor_drivers/mag/mmc5983ma_math.h"
#include "sensor_drivers/servos/servo_t75.h"
#include "sensor_drivers/servos/canard_lock.h"
#ifdef ACS5_SERVO_BENCH
#include "sensor_drivers/servos/servo_bench.h"
#endif
#include "tasks/gnss_task.h"
#include "tasks/sd_log_task.h"
#include "utils/mathx.h"
#include "utils/quat.h"
#include "utils/fault_record.h"
#include "utils/timestamp.h"
#include "utils/watchdog.h"
#include "spi.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "tim.h"
#include "usb_device.h"
#include "usb_print.h"
#include "buzzer/buzzer.h"
#include "buzzer/buzzer_code.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

/* -- Global Sensor Instances --------------------------------------------- */
static iim42653_t   g_imu;
static ms5611_t     g_baro;
static mmc5983ma_t  g_mag;
static servo_bank_t75_t g_servos;

/* Latest driver samples. */
typedef struct
{
    iim42653_sample_t  imu_sample;
    ms5611_sample_t    baro_sample;   /* last published; timestamp 0 = none yet */
    mmc5983ma_sample_t mag_sample;
} flight_data_t;

/* Flight-loop state; static to keep the task stack small. */
static flight_data_t  g_fd;
static flight_core_t  g_core;
static gnss_fix_t     g_gnss;
static uint32_t       g_loop_counter;
static uint32_t       g_imu_fail_streak;
static float          g_mag_ref_ut;
static uint32_t       g_mag_ref_n;
static uint32_t       g_mag_last_ok_ms;
static bool           g_mag_seen;
static bool           g_baro_up;
static bool           g_mag_up;
static bool           g_calib_reported;
static bool           g_camera_on;
static fault_record_t g_prev_fault;
static bool           g_have_prev_fault;
/* Booted from a fault or watchdog reset, possibly in flight: canards neutral and locked. */
static bool           g_safe_mode;

/* Loop timing since the last telemetry report. Every dt is a constant, so an
 * overrunning loop silently desynchronises the integrators from wall time. */
static uint32_t       g_last_report_ms;
static uint32_t       g_overrun_count;
static uint32_t       g_busy_max_cycles;


/* SPLIT V3 camera: MOSFET gate HIGH powers it. Only PC1 is driven. */
static void camera_set_enabled(bool on)
{
    GPIO_PinState s = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(CAM2_GPIO_Port, CAM2_Pin, s); /* PC1 */
}

static void halt_forever(const char *msg)
{
    for (;;)
    {
        USB_PRINTF("[FATAL] %s\r\n", msg);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

_Static_assert(SERVO_T75_FIN_COUNT == CANARD_COUNT, "one servo channel per canard");
_Static_assert(sizeof(((log_record_t *)0)->ctrl_fin_us) / sizeof(uint16_t) == CANARD_COUNT,
               "log record holds one pulse per canard");
_Static_assert(sizeof(((log_record_t *)0)->ctrl_fin_cmd_rad) / sizeof(float) == CANARD_COUNT,
               "log record holds one command per canard");

/* -- Timing & Logging ----------------------------------------------------- */
#define LOG_INTERVAL_FLIGHT    SEC_TO_TICKS(0.008f)
#define LOG_INTERVAL_STANDBY   SEC_TO_TICKS(0.24f)   /* bench-testing rate */
#define STANDBY_RESET_INTERVAL SEC_TO_TICKS(24.0f)
#define TELEMETRY_INTERVAL     HZ_TO_TICKS(12.5f)
/* |B| reference: mean of the first pad samples; later samples must stay within MAG_REF_TOL. */
#define MAG_REF_SAMPLES        100u
#define MAG_REF_TOL            0.3f
/* A brown-out of the IMU alone powers its sensors off; reads then fail forever. */
#define IMU_REINIT_AFTER       SEC_TO_TICKS(0.1f)
#define IMU_REINIT_EVERY       SEC_TO_TICKS(1.0f)

/* A mag that has not produced a plausible sample for this long reports FAIL. */
#define MAG_HEALTH_MAX_AGE_MS  1000u
/* Upper bound on waiting for the SD mount before the startup chime decision. */
#define SD_MOUNT_WAIT_MS       5000u
/* Kicked once per 2 ms tick; long enough for the slowest pad tick (console bursts). */
#define WATCHDOG_TIMEOUT_MS    100u
/* Servo travel from full deflection to neutral before the lock closes on the canards. */
#define SAFE_NEUTRAL_SETTLE_MS 500u
/* Baro and mag report FAIL until their first sample; codes wait that long out. */
#define PAD_CODE_GRACE         SEC_TO_TICKS(1.0f)

/* Rising C-major arpeggio, ~0.7 s. */
static const BuzzerNote_t STARTUP_CHIME[] = {
    { 2093, 120 },
    { 2637, 120 },
    { 3136, 120 },
    { 4186, 300 },
};
static const uint16_t STARTUP_CHIME_LEN =
    (uint16_t)(sizeof(STARTUP_CHIME) / sizeof(STARTUP_CHIME[0]));


#ifdef ACS5_SERVO_BENCH
static void run_servo_bench(servo_bank_t75_t *servos)
{
    USB_PRINTF("[BENCH] Servo bench build - flight loop disabled\r\n");

    const uint32_t   t0          = osKernelGetTickCount();
    uint32_t         wake        = t0;
    servo_bench_cmd_t prev       = { .active_fin = -2 };
    float            prev_deg    = 0.0f;

    for (;;)
    {
        servo_bench_cmd_t cmd = servo_bench_cmd_at(osKernelGetTickCount() - t0);

        for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; i++)
            servo_bank_t75_set_angle_deg(servos, i, cmd.fin_deg[i]);
        servo_bank_t75_tick(servos, CONTROL_TICK_MS);
        canard_lock_set_us(cmd.lock_us);

        float active_deg = (cmd.active_fin >= 0) ? cmd.fin_deg[cmd.active_fin] : 0.0f;
        if (cmd.active_fin != prev.active_fin || cmd.lock_us != prev.lock_us ||
            active_deg != prev_deg)
        {
            if (cmd.active_fin >= 0)
                USB_PRINTF("[BENCH] %s %+.0f deg | target=%u us\r\n",
                           servo_bench_socket_name((uint8_t)cmd.active_fin), (double)active_deg,
                           (unsigned)servos->target_us[cmd.active_fin]);
            else
                USB_PRINTF("[BENCH] LOCK %s pulse=%u us\r\n",
                           cmd.lock_us == CANARD_LOCK_US_LOCKED ? "CLOSED" : "OPEN",
                           (unsigned)cmd.lock_us);
            prev     = cmd;
            prev_deg = active_deg;
        }

        wake += CONTROL_TICK_MS;
        osDelayUntil(wake);
    }
}
#endif

/* ZYX Euler by axis; z is the airframe roll axis. */
static void print_attitude_deg(const float euler_rad[3])
{
    USB_PRINTF("EUL x:%7.2f y:%7.2f z:%7.2f deg\r\n",
               (double)(euler_rad[0] * RAD2DEG),
               (double)(euler_rad[1] * RAD2DEG),
               (double)(euler_rad[2] * RAD2DEG));
}


static bool imu_configure(void)
{
    iim42653_config_t cfg = iim42653_config_rocket_default();
    cfg.axes = BOARD_IMU_REMAP;
    return iim42653_configure(&g_imu, &cfg);
}

/* One blocking IMU bring-up, for boot: soft reset, ID check, configuration, start-up wait. */
static bool imu_bring_up(void)
{
    if (!iim42653_init(&g_imu, &hspi2, IMU_CS_GPIO_Port, IMU_CS_Pin) || !imu_configure())
        return false;
    vTaskDelay(pdMS_TO_TICKS(IIM42653_STARTUP_MS));
    return true;
}

/* In-loop IMU re-init, one step per tick so the loop never sleeps. */
typedef enum { IMU_REINIT_IDLE, IMU_REINIT_RESETTING, IMU_REINIT_STARTING } imu_reinit_t;
static imu_reinit_t g_imu_reinit;
static uint32_t     g_imu_reinit_wait;   /* ticks left in the current step */

/* +1: the step that starts a wait runs mid-tick, so a full wait needs one tick more. */
#define MS_TO_WAIT_TICKS(ms) (SEC_TO_TICKS((float)(ms) / 1000.0f) + 1u)

/* Advances a running re-init; false once there is none, so the IMU may be read. */
static bool imu_reinit_step(void)
{
    if (g_imu_reinit == IMU_REINIT_IDLE)
        return false;
    if (g_imu_reinit_wait > 0u && --g_imu_reinit_wait > 0u)
        return true;

    if (g_imu_reinit == IMU_REINIT_RESETTING)
    {
        const bool ok = iim42653_init_after_reset(&g_imu) && imu_configure();
        USB_PRINTF("[WARN] IMU re-init %s\r\n", ok ? "OK" : "FAILED");
        g_imu_reinit      = ok ? IMU_REINIT_STARTING : IMU_REINIT_IDLE;
        g_imu_reinit_wait = MS_TO_WAIT_TICKS(IIM42653_STARTUP_MS);
        return ok;
    }
    g_imu_reinit = IMU_REINIT_IDLE;
    return false;
}

static void imu_reinit_start(void)
{
    if (!iim42653_reset(&g_imu, &hspi2, IMU_CS_GPIO_Port, IMU_CS_Pin))
    {
        USB_PRINTF("[WARN] IMU re-init FAILED (reset)\r\n");
        return;
    }
    g_imu_reinit      = IMU_REINIT_RESETTING;
    g_imu_reinit_wait = MS_TO_WAIT_TICKS(IIM42653_SOFT_RESET_MS);
}

/* Print the fault that reset the previous run, if any; it is kept for [HEALTH]. */
static void report_previous_fault(void)
{
    if (!g_have_prev_fault)
        return;
    const fault_record_t *f = &g_prev_fault;
    USB_PRINTF("[FAULT] previous run: %s pc=0x%08lx lr=0x%08lx cfsr=0x%08lx hfsr=0x%08lx "
               "bfar=0x%08lx mmfar=0x%08lx at %s:%lu\r\n",
               fault_record_kind_name(f->kind), (unsigned long)f->pc, (unsigned long)f->lr,
               (unsigned long)f->cfsr, (unsigned long)f->hfsr, (unsigned long)f->bfar,
               (unsigned long)f->mmfar, f->file ? f->file : "-", (unsigned long)f->line);
}

/* IMU is mandatory and halts on failure; baro and mag only report. */
static void sensors_init(void)
{
    /* -- IMU -------------------------------------------------------------- */
    /* No estimation or control without inertial data: a dead IMU keeps the vehicle
     * on the pad (no servo arming, no canard unlock, no control loop). */
    /* configure() fails the same way on a bad remap as on a dead part; name the remap. */
    const axes_remap_t imu_remap = BOARD_IMU_REMAP;
    if (!axes_remap_is_rotation(&imu_remap))
        halt_forever("BOARD_IMU_REMAP is not a rotation - check axes.h");
    bool imu_up = false;
    for (int attempt = 1; attempt <= 3 && !imu_up; attempt++)
    {
        imu_up = imu_bring_up();
        if (!imu_up)
        {
            USB_PRINTF("[ERROR] IMU bring-up FAILED (attempt %d/3)\r\n", attempt);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
    if (!imu_up)
        halt_forever("IMU dead - control loop not started");
    USB_PRINTF("[OK] IMU Initialized\r\n");

    /* -- Barometer -------------------------------------------------------- */
    ms5611_config_t baro_cfg = ms5611_config_rocket_default();
    for (int attempt = 1; attempt <= 3 && !g_baro_up; attempt++)
    {
        g_baro_up = ms5611_init(&g_baro, &hspi2, BARO_CS_GPIO_Port, BARO_CS_Pin, &baro_cfg);
        if (!g_baro_up)
            USB_PRINTF("[ERROR] Baro init FAILED (attempt %d/3)\r\n", attempt);
    }
    if (g_baro_up)
        USB_PRINTF("[OK] Baro Initialized\r\n");


    mmc5983ma_config_t mag_cfg = mmc5983ma_config_rocket_default();
    mag_cfg.axes = BOARD_MAG_REMAP;
    if (!axes_remap_is_rotation(&mag_cfg.axes))
        USB_PRINTF("[ERROR] BOARD_MAG_REMAP is not a rotation - check axes.h\r\n");
    if (!mmc5983ma_init(&g_mag, &hspi2, MAG_CS_GPIO_Port, MAG_CS_Pin))
        USB_PRINTF("[ERROR] Mag init FAILED (ID 0x%02X, expected 0x30)\r\n",
                   (unsigned)g_mag.product_id);
    else if (!mmc5983ma_configure(&g_mag, &mag_cfg))
        USB_PRINTF("[ERROR] Mag configure FAILED\r\n");
    else
    {
        g_mag_up = true;
        USB_PRINTF("[OK] Mag Initialized\r\n");
    }
}

/* Servos to neutral and canards locked; halts if PWM cannot start. */
static void actuators_init(void)
{
    servo_t75_config_t servo_cfg = servo_t75_config_rocket_default();
    if (!servo_bank_t75_init(&g_servos, &htim3, &servo_cfg) ||
        !canard_lock_init(&htim2))
        halt_forever("Servo / lock PWM init failed");

    if (g_safe_mode)
    {
        /* The canards may be deflected and moving in flight: neutral first, then lock. */
        servo_bank_t75_arm(&g_servos);
        osDelay(SAFE_NEUTRAL_SETTLE_MS);
        canard_lock_set_us(CANARD_LOCK_US_LOCKED);
        USB_PRINTF("[SAFE] Fault reset: canards neutral and locked, control off until reset\r\n");
        return;
    }

    canard_lock_set_us(CANARD_LOCK_US_UNLOCKED);
    osDelay(3000);
    canard_lock_set_us(CANARD_LOCK_US_LOCKED);
    vTaskDelay(pdMS_TO_TICKS(50));

    servo_bank_t75_arm(&g_servos);
    USB_PRINTF("[OK] Servos armed (neutral), canards locked\r\n");
}

/* Waits (bounded) for the SD mount to resolve, reports it, and plays the startup
 * chime only if baro and SD are up (the IMU already is, or the task halted). */
static void report_sd_and_chime(void)
{
    if (g_safe_mode)
        return;
    const uint32_t t0 = osKernelGetTickCount();
    while (sd_log_state() == SD_LOG_MOUNTING &&
           osKernelGetTickCount() - t0 < SD_MOUNT_WAIT_MS)
        osDelay(50);

    const sd_log_state_t sd = sd_log_state();
    switch (sd)
    {
        case SD_LOG_RUNNING:
            USB_PRINTF("[LOG] writing %s\r\n", sd_log_filename());
            break;
        case SD_LOG_MOUNT_FAILED:
            USB_PRINTF("[ERROR] SD mount failed: %s\r\n", sd_log_error());
            break;
        case SD_LOG_OPEN_FAILED:
            USB_PRINTF("[ERROR] SD log file open failed: %s\r\n", sd_log_error());
            break;
        default:
            USB_PRINTF("[ERROR] SD still mounting after %lu s\r\n",
                       (unsigned long)(SD_MOUNT_WAIT_MS / 1000u));
            break;
    }

    if (g_baro_up && sd == SD_LOG_RUNNING)
    {
        Buzzer_PlayMelody(STARTUP_CHIME, STARTUP_CHIME_LEN);
        USB_PRINTF("[OK] Startup chime played\r\n");
    }
    else
    {
        USB_PRINTF("[WARN] No startup chime: pad error code follows\r\n");
    }
}

/* ===========================================================================
 *  Pad health
 * =========================================================================== */

typedef struct
{
    bool imu, baro, mag, sd;
} pad_health_t;

static pad_health_t pad_health(bool baro_valid)
{
    const uint32_t now_ms = osKernelGetTickCount();
    return (pad_health_t){
        .imu  = g_imu_fail_streak == 0u,
        .baro = g_baro_up && baro_valid,
        .mag  = g_mag_up && g_mag_seen && now_ms - g_mag_last_ok_ms < MAG_HEALTH_MAX_AGE_MS,
        .sd   = sd_log_state() == SD_LOG_RUNNING,
    };
}

/* Error code of the first failing unit, most critical first: 1 IMU, 2 baro, 3 SD, 4 mag;
 * 0 when all are up. */
static uint8_t pad_error_code(const pad_health_t *h)
{
    if (!h->imu)  return 1u;
    if (!h->baro) return 2u;
    if (!h->sd)   return 3u;
    if (!h->mag)  return 4u;
    return 0u;
}

/* Ready: calibrated, pad datum set, no fault. Announced once on the console and the buzzer. */
static bool     g_ready_announced;
static uint32_t g_ready_ms;

static void announce_ready(const pad_health_t *h)
{
    if (g_ready_announced || !g_core.est.calib.done || !g_core.datum.set || pad_error_code(h) != 0u)
        return;
    g_ready_announced = true;
    g_ready_ms        = osKernelGetTickCount();
    USB_PRINTF("[READY] Calibrated, pad datum set, all units up\r\n");
}

/* Pad error code or the ready tone in STANDBY; silent in every other state. */
static void pad_buzzer_tick(const pad_health_t *h)
{
    const uint32_t now_ms = osKernelGetTickCount();
    const bool on = g_core.sm.state == FLIGHT_STATE_STANDBY && g_loop_counter >= PAD_CODE_GRACE &&
                    (buzzer_code_tone_on(pad_error_code(h), now_ms) ||
                     (g_ready_announced && buzzer_ready_tone_on(now_ms - g_ready_ms)));
    if (on)
        Buzzer_On();
    else
        Buzzer_Off();
}

static const char *ok_fail(bool ok)
{
    return ok ? "OK" : "FAIL";
}

static const char *gnss_fix_name(const gnss_fix_t *g)
{
    if (g->link == GNSS_LINK_STARTING) return "START";
    if (g->link == GNSS_LINK_FAILED)   return "LINK_FAIL";
    switch (g->pvt.fix_type)
    {
        case UBX_FIX_2D:      return "2D";
        case UBX_FIX_3D:      return "3D";
        case UBX_FIX_GNSS_DR: return "3D+DR";
        default:              return "NOFIX";
    }
}

static void print_health(const pad_health_t *h)
{
    const sd_log_state_t sd = sd_log_state();
    const char *sd_text = sd == SD_LOG_RUNNING  ? sd_log_filename()
                        : sd == SD_LOG_MOUNTING ? "MOUNTING"
                                                : sd_log_error();
    USB_PRINTF("[HEALTH] IMU %s BARO %s MAG %s SD %s GNSS %s sv=%u datum=%s "
               "spi_err=%lu gnss_err=%lu",
               ok_fail(h->imu), ok_fail(h->baro), ok_fail(h->mag), sd_text,
               gnss_fix_name(&g_gnss), (unsigned)g_gnss.pvt.num_sv,
               g_core.datum.set ? "SET" : "UNSET",
               (unsigned long)(g_imu.dev.errors + g_baro.dev.errors + g_mag.dev.errors),
               (unsigned long)g_gnss.errors);
    if (g_have_prev_fault)
        USB_PRINTF(" FAULT %s", fault_record_kind_name(g_prev_fault.kind));
    if (g_have_prev_fault && g_prev_fault.file != NULL)
        USB_PRINTF(" %s:%lu", g_prev_fault.file, (unsigned long)g_prev_fault.line);
    else if (g_have_prev_fault && g_prev_fault.kind != FAULT_RECORD_WATCHDOG)
        USB_PRINTF(" pc=0x%08lx lr=0x%08lx",
                   (unsigned long)g_prev_fault.pc, (unsigned long)g_prev_fault.lr);
    USB_PRINTF("\r\n");
}

/* ===========================================================================
 *  Per-tick steps, in loop order
 * =========================================================================== */

/* IMU at the loop rate, re-initialising a part that stopped answering. A failed
 * read leaves the previous sample in place; the return value tells the estimator
 * not to integrate it again. */
static bool read_imu(void)
{
    if (!imu_reinit_step() && iim42653_read(&g_imu, &g_fd.imu_sample))
    {
        g_imu_fail_streak = 0;
        return true;
    }

    g_imu_fail_streak++;
    /* Printing costs real loop time, so report the onset and then at most once a second. */
    if (g_imu_fail_streak == 1u || g_imu_fail_streak % SEC_TO_TICKS(1.0f) == 0u)
        USB_PRINTF("[WARN] IMU read failed (streak %lu)\r\n", (unsigned long)g_imu_fail_streak);
    if (g_imu_fail_streak >= IMU_REINIT_AFTER &&
        (g_imu_fail_streak - IMU_REINIT_AFTER) % IMU_REINIT_EVERY == 0u &&
        g_imu_reinit == IMU_REINIT_IDLE)
        imu_reinit_start();
    return false;
}

/* Best-effort: a failed or implausible read leaves the previous sample in place and
 * only drops mag_valid for this tick, which Mahony treats as gyro-only. */
static bool read_mag(void)
{
    if (g_loop_counter % FLIGHT_CORE_MAG_POLL_TICKS != 0 || !mmc5983ma_read(&g_mag, &g_fd.mag_sample))
        return false;

    /* A nearby magnet or current loop shifts |B| before it saturates. */
    bool ok = true;
    const float mag = vec3_norm(g_fd.mag_sample.field_ut);
    if (g_mag_ref_n < MAG_REF_SAMPLES && g_core.sm.state == FLIGHT_STATE_STANDBY)
        g_mag_ref_ut += (mag - g_mag_ref_ut) / (float)(++g_mag_ref_n);
    else
        ok = g_mag_ref_n == MAG_REF_SAMPLES &&
             mmc5983ma_magnitude_plausible(mag, g_mag_ref_ut, MAG_REF_TOL);

    if (ok)
    {
        g_mag_last_ok_ms = osKernelGetTickCount();
        g_mag_seen       = true;
    }
    return ok;
}

/* One ms5611_update state per call; true when a sample was published into g_fd this tick. */
static bool poll_baro(void)
{
    if (g_loop_counter % FLIGHT_CORE_BARO_POLL_TICKS != 0)
        return false;
    ms5611_update(&g_baro);
    return ms5611_take(&g_baro, &g_fd.baro_sample);
}

static flight_core_input_t build_core_input(bool imu_ok, bool mag_ok, bool baro_new)
{
    flight_core_input_t in = { .imu_ok = imu_ok, .mag_ok = mag_ok, .baro_new = baro_new };
    for (int i = 0; i < 3; i++) {
        in.accel_mps2[i] = g_fd.imu_sample.accel_mps2[i];
        in.gyro_rads[i]  = g_fd.imu_sample.gyro_rads[i];
        in.mag_ut[i]     = g_fd.mag_sample.field_ut[i];
    }
    const ms5611_sample_t *b = &g_fd.baro_sample;
    in.baro_pressure_pa = b->pressure_pa;
    in.baro_temp_c      = b->temperature_c;
    in.baro_dt_s        = b->dt_s;
    in.baro_age_us = (b->timestamp_us != 0u) ? timestamp_us() - b->timestamp_us : UINT32_MAX;
    return in;
}

/* Console, camera and log-cutoff notice for a flight-state change made by this tick. */
static void report_state_change(void)
{
    /* Prints are off in flight; back on the pad they resume first so the
     * transition line itself goes out. */
    if (g_core.sm.state == FLIGHT_STATE_STANDBY)
        print_flag = true;

    USB_PRINTF("[STATE] -> %s | Az=%.1f m/s2  Alt=%.1f m  BaroVelZ=%.2f m/s\r\n",
               flight_state_name(g_core.sm.state), (double)g_core.est.acc_original[BODY_AXIS_ROLL],
               (double)g_core.est.pos[2], (double)g_core.sm.baro_vel_z);
    if (g_core.sm.state == FLIGHT_STATE_STANDBY)
        USB_PRINTF("[STATE] false launch #%lu - no climb on baro or IMU\r\n",
                   (unsigned long)g_core.sm.false_launch_count);

    if (g_core.sm.state != FLIGHT_STATE_STANDBY)
        print_flag = false;

    /* Power SPLIT V3 camera(s) as soon as we leave the pad. */
    if (!g_camera_on && g_core.sm.state != FLIGHT_STATE_STANDBY)
    {
        camera_set_enabled(true);
        g_camera_on = true;
    }
}

/* Canard commands to the servos (per-channel sign: AIRFRAME_CANARD_SERVO_SIGN) and the lock. */
static void drive_actuators(flight_core_output_t *out)
{
    if (g_safe_mode)
        *out = (flight_core_output_t){ .lock_open = false, .baro_valid = out->baro_valid };
    for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; i++)
        servo_bank_t75_set_angle_deg(&g_servos, i, out->fin_cmd_rad[i] * RAD2DEG);
    servo_bank_t75_tick(&g_servos, CONTROL_TICK_MS);
    canard_lock_set_us(out->lock_open ? CANARD_LOCK_US_UNLOCKED : CANARD_LOCK_US_LOCKED);
}

static bool log_due(void)
{
    if (g_core.sm.mission_complete)
        return false;
    return (g_core.sm.state == FLIGHT_STATE_STANDBY)
           ? (g_loop_counter % LOG_INTERVAL_STANDBY == 0)
           : (g_loop_counter % LOG_INTERVAL_FLIGHT  == 0);
}

static void fill_log_record(log_record_t *rec, const flight_core_output_t *out)
{
    const attitude_t *est  = &g_core.est;
    const att_ctrl_t *ctrl = &g_core.ctrl;
    *rec = (log_record_t){0};
    rec->tick_ms      = osKernelGetTickCount();
    rec->flight_state = (uint8_t)g_core.sm.state;
    rec->ctrl_phase   = (uint8_t)ctrl->phase;
    rec->ctrl_arm     = (uint8_t)g_core.arm.state;
    const iim42653_sample_t *imu = &g_fd.imu_sample;
    rec->flags = (uint8_t)((imu->accel_clipped              ? LOG_FLAG_ACCEL_CLIPPED    : 0u) |
                           (imu->gyro_clipped[0]            ? LOG_FLAG_GYRO_CLIPPED_X   : 0u) |
                           (imu->gyro_clipped[1]            ? LOG_FLAG_GYRO_CLIPPED_Y   : 0u) |
                           (imu->gyro_clipped[2]            ? LOG_FLAG_GYRO_CLIPPED_Z   : 0u) |
                           (est->rate_fresh                 ? LOG_FLAG_RATE_FRESH       : 0u) |
                           (g_gnss.fix_valid                ? LOG_FLAG_GNSS_FIX         : 0u) |
                           (out->lock_open                  ? LOG_FLAG_LOCK_OPEN        : 0u) |
                           (g_core.sm.launch_confirmed      ? LOG_FLAG_LAUNCH_CONFIRMED : 0u));
    for (int i = 0; i < 3; i++) {
        rec->pos_m[i]        = est->pos[i];
        rec->vel_mps[i]      = est->vel[i];
        rec->acc_mps2[i]     = est->acc[i];
        rec->ang_vel_rads[i] = est->ang_vel[i];
        /* Before the axis remap: the one thing a log cannot re-derive if the remap is wrong. */
        rec->accel_raw_mps2[i] = imu->accel_raw_mps2[i];
        rec->gyro_raw_rads[i]  = imu->gyro_raw_rads[i];
        rec->mag_raw_ut[i]     = g_fd.mag_sample.field_raw_ut[i];
        rec->ctrl_rate_sp_rads[i] = ctrl->rate_sp[i];
    }
    for (int i = 0; i < 2; i++) {
        rec->ctrl_tilt_sp_rad[i]   = ctrl->sp.s[i];
        rec->ctrl_tilt_meas_rad[i] = ctrl->tilt_meas[i];
    }
    for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; i++) {
        rec->ctrl_fin_cmd_rad[i] = out->fin_cmd_rad[i];
        rec->ctrl_fin_us[i]      = servo_bank_t75_current_pulse_us(&g_servos, i);
    }
    rec->q[0] = est->q.w;
    rec->q[1] = est->q.x;
    rec->q[2] = est->q.y;
    rec->q[3] = est->q.z;
    rec->baro_alt_m          = g_core.baro_alt_m;
    rec->baro_press_pa       = g_core.baro_pressure_pa;
    rec->baro_temp_c         = g_core.baro_temp_c;
    rec->qbar_pa             = g_core.qbar_pa;
    rec->false_launch_count  = (uint8_t)(g_core.sm.false_launch_count > 255u
                                             ? 255u : g_core.sm.false_launch_count);
    rec->gyro_bias_n         = est->gyro_bias_n;

    /* Non-blocking; a contended read keeps the previous snapshot. */
    (void)gnss_get_fix(&g_gnss);
    rec->gnss_num_sv   = g_gnss.pvt.num_sv;
    rec->gnss_lat_1e7  = g_gnss.pvt.lat_1e7;
    rec->gnss_lon_1e7  = g_gnss.pvt.lon_1e7;
    rec->gnss_h_msl_mm = g_gnss.pvt.h_msl_mm;
    memcpy(rec->gnss_ned_m, g_gnss.ned_m, sizeof rec->gnss_ned_m);
    memcpy(rec->gnss_vel_ned_mps, g_gnss.pvt.vel_ned_mps, sizeof rec->gnss_vel_ned_mps);
    rec->spi_errors  = g_imu.dev.errors + g_baro.dev.errors + g_mag.dev.errors;
    rec->gnss_errors = g_gnss.errors;
}

/* LD1 heartbeat, achieved loop rate, overruns, longest loop body, attitude. */
static void print_telemetry(const float eul[3])
{
    uint32_t now_ms = osKernelGetTickCount();
    uint32_t span   = now_ms - g_last_report_ms;
    g_last_report_ms = now_ms;

    HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
    USB_PRINTF("[%-7s] %.0f Hz ovr=%lu busy=%lu us | ", flight_state_name(g_core.sm.state),
               span ? (1000.0 * TELEMETRY_INTERVAL / (double)span) : 0.0,
               (unsigned long)g_overrun_count,
               (unsigned long)(g_busy_max_cycles / CYCLES_PER_US));
    g_busy_max_cycles = 0;
    print_attitude_deg(eul);
}

/* Rocket static on the pad: discard estimator drift and report health. Runs after
 * logging: docs/design.md#standby-drift-reset-ordering */
static void standby_reset(const pad_health_t *h)
{
    attitude_reset(&g_core.est);
    const attitude_t *est = &g_core.est;
    uint32_t log_dropped, log_errors;
    log_stats(&log_dropped, &log_errors);
    USB_PRINTF("[LOG] dropped=%lu errors=%lu\r\n",
               (unsigned long)log_dropped, (unsigned long)log_errors);
    print_health(h);
    USB_PRINTF("[RESET] Standby drift reset | BaroAlt=%.1f m  AccBias=[%.3f,%.3f,%.3f]"
               "  GyroBias=[%.4f,%.4f,%.4f] deg/s n=%lu still=%.1f s\r\n",
               (double)g_core.baro_alt_m,
               (double)est->acc_bias_w[0], (double)est->acc_bias_w[1], (double)est->acc_bias_w[2],
               (double)(est->gyro_bias[0] * RAD2DEG), (double)(est->gyro_bias[1] * RAD2DEG),
               (double)(est->gyro_bias[2] * RAD2DEG), (unsigned long)est->gyro_bias_n,
               (double)((float)est->still_ticks * CONTROL_DT_S));
}

/* ===========================================================================
 *  Flight Task
 * =========================================================================== */
void StartFlightTask(void *argument)
{
    (void)argument;
    MX_USB_DEVICE_Init();

    g_have_prev_fault = fault_record_take(&g_prev_fault);
    g_safe_mode       = g_have_prev_fault;
    if (g_safe_mode)
    {
        timestamp_init();
        actuators_init();
    }
    else
    {
        vTaskDelay(pdMS_TO_TICKS(5000));
        timestamp_init();
        vTaskDelay(pdMS_TO_TICKS(3000));
    }

    USB_PRINTF("[BOOT] ACS5 flight task starting\r\n");
    report_previous_fault();

    sensors_init();
    if (!g_safe_mode)
        actuators_init();

#ifdef ACS5_SERVO_BENCH
    /* Separate build so the bench sequence cannot exist in flight firmware. */
    run_servo_bench(&g_servos);
#endif

    camera_set_enabled(false);
    USB_PRINTF("[OK] Cameras OFF (SPLIT V3 MOSFET low)\r\n");

    Buzzer_Init(&htim15);
    report_sd_and_chime();

    flight_core_init(&g_core);

    USB_PRINTF("[BOOT] Gravity calibration starting (%d samples = %.0f s)\r\n",
               g_core.est.cfg.n_calib, (double)((float)g_core.est.cfg.n_calib / CONTROL_LOOP_HZ));
    USB_PRINTF("[BOOT] Entering main loop @ %.0f Hz (STANDBY)\r\n", (double)CONTROL_LOOP_HZ);

    uint32_t wake_time = osKernelGetTickCount();
    g_last_report_ms   = wake_time;
    watchdog_start(WATCHDOG_TIMEOUT_MS);

    for (;;)
    {
        watchdog_kick();
        const uint32_t body_start = timestamp_cycles();

        const bool imu_ok   = read_imu();
        const bool mag_ok   = read_mag();
        const bool baro_new = poll_baro();
        const flight_core_input_t in = build_core_input(imu_ok, mag_ok, baro_new);

        const flight_state_t prev_state = g_core.sm.state;
        flight_core_output_t out;
        flight_tick(&g_core, &in, &out);

        if (g_core.sm.state != prev_state)
            report_state_change();
        drive_actuators(&out);

        const bool do_log       = log_due();
        const bool do_telemetry = (g_loop_counter % TELEMETRY_INTERVAL == 0);
        if (do_log)
        {
            log_record_t rec;
            fill_log_record(&rec, &out);
            log_publish(&rec);
        }

        if (do_telemetry)
        {
            float eul[3];
            attitude_euler(&g_core.est, eul);
            print_telemetry(eul);
        }

        const pad_health_t health = pad_health(out.baro_valid);
        /* First report once baro and mag have had their grace period. */
        if (g_loop_counter == PAD_CODE_GRACE)
            print_health(&health);
        if (g_core.est.calib.done && !g_calib_reported) {
            g_calib_reported = true;
            USB_PRINTF("[CALIB] Done. |g|=%.3f m/s2 - filter is live.\r\n",
                       (double)g_core.est.calib.mag_mean);
            print_health(&health);
        }
        if (!g_safe_mode)
            announce_ready(&health);
        pad_buzzer_tick(&health);

        if (g_core.sm.state == FLIGHT_STATE_STANDBY &&
            g_loop_counter > 0 && g_loop_counter % STANDBY_RESET_INTERVAL == 0)
            standby_reset(&health);

        const uint32_t body_cycles = timestamp_cycles() - body_start;
        if (body_cycles > g_busy_max_cycles)
            g_busy_max_cycles = body_cycles;
        g_loop_counter++;
        wake_time += CONTROL_TICK_MS;
        /* Signed compare so the count stays right across the tick-count wrap. */
        if ((int32_t)(osKernelGetTickCount() - wake_time) >= 0)
            g_overrun_count++;
        osDelayUntil(wake_time);
    }
}
