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
#include "cmsis_os2.h"
#include "tim.h"
#include "usb_device.h"
#include "usb_print.h"
#include "buzzer/buzzer.h"
#include "buzzer/buzzer_code.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

/* -- Global Sensor Instances -- */
static iim42653_t s_imu;
static ms5611_t s_baro;
static mmc5983ma_t s_mag;
static servo_bank_t75_t s_servos;

/* Latest driver samples. */
typedef struct
{
    iim42653_sample_t imu_sample;
    ms5611_sample_t baro_sample; /* last published; timestamp 0 = none yet */
    mmc5983ma_sample_t mag_sample;
} flight_data_t;

/* Flight-loop state; static to keep the task stack small. */
static flight_data_t s_fd;
static flight_core_t s_core;
static gnss_fix_t s_gnss;
static uint32_t s_loop_counter;
static uint32_t s_imu_fail_streak;
static bool s_baro_up;
static bool s_calib_reported;
static fault_record_t s_prev_fault;
static bool s_have_prev_fault;
/* Booted from a fault or watchdog reset, possibly in flight: canards neutral and locked. */
static bool s_safe_mode;

/* Loop timing since the last telemetry report. Every dt is a constant, so an
 * overrunning loop silently desynchronises the integrators from wall time. */
static uint32_t s_last_report_ms;
static uint32_t s_overrun_count;
static uint32_t s_busy_max_cycles;

/* SPLIT V3 camera: MOSFET gate HIGH powers it. Only PC1 is driven. */
static void camera_set_enabled(bool on)
{
    GPIO_PinState s = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(CAM2_GPIO_Port, CAM2_Pin, s); /* PC1 */
}

static void halt_forever(const char *msg)
{
    for (;;) {
        USB_PRINTF("[FATAL] %s\r\n", msg);
        osDelay(1000);
    }
}

_Static_assert(sizeof(((log_record_t *)0)->ctrl_fin_us) / sizeof(uint16_t) == CANARD_COUNT,
               "log record holds one pulse per canard");
_Static_assert(sizeof(((log_record_t *)0)->ctrl_fin_cmd_rad) / sizeof(float) == CANARD_COUNT,
               "log record holds one command per canard");

/* -- Timing & Logging -- */
#define LOG_INTERVAL_FLIGHT  SEC_TO_TICKS(0.008f)
#define LOG_INTERVAL_STANDBY SEC_TO_TICKS(0.24f) /* bench-testing rate */
#define PAD_STATUS_INTERVAL  SEC_TO_TICKS(24.0f)
#define TELEMETRY_INTERVAL   HZ_TO_TICKS(1.0f)
#define HEARTBEAT_INTERVAL   HZ_TO_TICKS(12.5f)
/* A brown-out of the IMU alone powers its sensors off; reads then fail forever. */
#define IMU_REINIT_AFTER SEC_TO_TICKS(0.1f)
#define IMU_REINIT_EVERY SEC_TO_TICKS(1.0f)

/* Upper bound on waiting for the SD mount before the startup chime decision. */
#define SD_MOUNT_WAIT_MS 5000u
/* Kicked once per 2 ms tick; long enough for the slowest pad tick (console bursts). */
#define WATCHDOG_TIMEOUT_MS 100u
/* Servo travel from full deflection to neutral before the lock closes on the canards. */
#define SAFE_NEUTRAL_SETTLE_MS 500u
/* Baro and mag report FAIL until their first sample; codes wait that long out. */
#define PAD_CODE_GRACE       SEC_TO_TICKS(1.0f)
#define SENSOR_INIT_ATTEMPTS 3
/* Lets a terminal attach to the USB CDC port before the boot report. */
#define BOOT_CONSOLE_WAIT_MS 8000u

/* Rising C-major arpeggio, ~0.7 s. */
static const BuzzerNote_t STARTUP_CHIME[] = {
    {2093, 120},
    {2637, 120},
    {3136, 120},
    {4186, 300},
};
static const uint16_t STARTUP_CHIME_LEN = (uint16_t)(sizeof(STARTUP_CHIME) / sizeof(STARTUP_CHIME[0]));

#ifdef ACS5_SERVO_BENCH
static void run_servo_bench(servo_bank_t75_t *servos)
{
    USB_PRINTF("[BENCH] Servo bench build - flight loop disabled\r\n");

    const uint32_t t0      = osKernelGetTickCount();
    uint32_t wake          = t0;
    servo_bench_cmd_t prev = {.active_fin = -2};
    float prev_deg         = 0.0f;

    for (;;) {
        servo_bench_cmd_t cmd = servo_bench_cmd_at(osKernelGetTickCount() - t0);

        for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; i++)
            servo_bank_t75_set_angle_deg(servos, i, cmd.fin_deg[i]);
        servo_bank_t75_tick(servos, CONTROL_TICK_MS);
        canard_lock_set_us(cmd.lock_us);

        float active_deg = (cmd.active_fin >= 0) ? cmd.fin_deg[cmd.active_fin] : 0.0f;
        if (cmd.active_fin != prev.active_fin || cmd.lock_us != prev.lock_us || active_deg != prev_deg) {
            if (cmd.active_fin >= 0)
                USB_PRINTF("[BENCH] %s %+.0f deg | target=%u us\r\n",
                           servo_bench_socket_name((uint8_t)cmd.active_fin), (double)active_deg,
                           (unsigned)servos->target_us[cmd.active_fin]);
            else
                USB_PRINTF("[BENCH] LOCK %s pulse=%u us\r\n",
                           cmd.lock_us == CANARD_LOCK_US_LOCKED ? "CLOSED" : "OPEN", (unsigned)cmd.lock_us);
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
    USB_PRINTF("EUL x:%7.2f y:%7.2f z:%7.2f deg\r\n", (double)(euler_rad[0] * RAD2DEG),
               (double)(euler_rad[1] * RAD2DEG), (double)(euler_rad[2] * RAD2DEG));
}

static bool imu_configure(void)
{
    iim42653_config_t cfg = iim42653_config_rocket_default();
    cfg.axes              = BOARD_IMU_REMAP;
    return iim42653_configure(&s_imu, &cfg);
}

/* One blocking IMU bring-up, for boot: soft reset, ID check, configuration, start-up wait. */
static bool imu_bring_up(void)
{
    if (!iim42653_init(&s_imu, &hspi2, IMU_CS_GPIO_Port, IMU_CS_Pin) || !imu_configure()) return false;
    osDelay(IIM42653_STARTUP_MS);
    return true;
}

/* In-loop IMU re-init, one step per tick so the loop never sleeps. */
typedef enum
{
    IMU_REINIT_IDLE,
    IMU_REINIT_RESETTING,
    IMU_REINIT_STARTING
} imu_reinit_t;
static imu_reinit_t s_imu_reinit;
static uint32_t s_imu_reinit_wait; /* ticks left in the current step */

/* +1: the step that starts a wait runs mid-tick, so a full wait needs one tick more. */
#define MS_TO_WAIT_TICKS(ms) (SEC_TO_TICKS((float)(ms) / 1000.0f) + 1u)

/* Advances a running re-init; false once there is none, so the IMU may be read. */
static bool imu_reinit_step(void)
{
    if (s_imu_reinit == IMU_REINIT_IDLE) return false;
    if (s_imu_reinit_wait > 0u && --s_imu_reinit_wait > 0u) return true;

    if (s_imu_reinit == IMU_REINIT_RESETTING) {
        const bool ok = iim42653_init_after_reset(&s_imu) && imu_configure();
        USB_PRINTF("[WARN] IMU re-init %s\r\n", ok ? "OK" : "FAILED");
        s_imu_reinit      = ok ? IMU_REINIT_STARTING : IMU_REINIT_IDLE;
        s_imu_reinit_wait = MS_TO_WAIT_TICKS(IIM42653_STARTUP_MS);
        return ok;
    }
    s_imu_reinit = IMU_REINIT_IDLE;
    return false;
}

static void imu_reinit_start(void)
{
    if (!iim42653_reset(&s_imu, &hspi2, IMU_CS_GPIO_Port, IMU_CS_Pin)) {
        USB_PRINTF("[WARN] IMU re-init FAILED (reset)\r\n");
        return;
    }
    s_imu_reinit      = IMU_REINIT_RESETTING;
    s_imu_reinit_wait = MS_TO_WAIT_TICKS(IIM42653_SOFT_RESET_MS);
}

/* Print the fault that reset the previous run, if any; it is kept for [HEALTH]. */
static void report_previous_fault(void)
{
    if (!s_have_prev_fault) return;
    const fault_record_t *f = &s_prev_fault;
    if (f->kind == FAULT_RECORD_STACK) {
        USB_PRINTF("[FAULT] previous run: %s task=%s\r\n", fault_record_kind_name(f->kind),
                   f->file ? f->file : "?");
        return;
    }
    USB_PRINTF("[FAULT] previous run: %s pc=0x%08lx lr=0x%08lx cfsr=0x%08lx hfsr=0x%08lx "
               "bfar=0x%08lx mmfar=0x%08lx at %s:%lu\r\n",
               fault_record_kind_name(f->kind), (unsigned long)f->pc, (unsigned long)f->lr,
               (unsigned long)f->cfsr, (unsigned long)f->hfsr, (unsigned long)f->bfar,
               (unsigned long)f->mmfar, f->file ? f->file : "-", (unsigned long)f->line);
}

/* IMU is mandatory and halts on failure; baro and mag only report. */
static void sensors_init(void)
{
    /* -- IMU -- */
    /* configure() fails the same way on a bad remap as on a dead part; name the remap. */
    const axes_remap_t imu_remap = BOARD_IMU_REMAP;
    if (!axes_remap_is_rotation(&imu_remap)) halt_forever("BOARD_IMU_REMAP is not a rotation - check axes.h");
    bool imu_up = false;
    for (int attempt = 1; attempt <= SENSOR_INIT_ATTEMPTS && !imu_up; attempt++) {
        imu_up = imu_bring_up();
        if (!imu_up) {
            USB_PRINTF("[ERROR] IMU bring-up FAILED (attempt %d/%d)\r\n", attempt, SENSOR_INIT_ATTEMPTS);
            osDelay(100);
        }
    }
    if (!imu_up) halt_forever("IMU dead - control loop not started");
    USB_PRINTF("[OK] IMU Initialized\r\n");

    /* -- Barometer -- */
    ms5611_config_t baro_cfg = ms5611_config_rocket_default();
    for (int attempt = 1; attempt <= SENSOR_INIT_ATTEMPTS && !s_baro_up; attempt++) {
        s_baro_up = ms5611_init(&s_baro, &hspi2, BARO_CS_GPIO_Port, BARO_CS_Pin, &baro_cfg);
        if (!s_baro_up)
            USB_PRINTF("[ERROR] Baro init FAILED (attempt %d/%d)\r\n", attempt, SENSOR_INIT_ATTEMPTS);
    }
    if (s_baro_up) USB_PRINTF("[OK] Baro Initialized\r\n");

    mmc5983ma_config_t mag_cfg = mmc5983ma_config_rocket_default();
    mag_cfg.axes               = BOARD_MAG_REMAP;
    if (!axes_remap_is_rotation(&mag_cfg.axes))
        USB_PRINTF("[ERROR] BOARD_MAG_REMAP is not a rotation - check axes.h\r\n");
    if (!mmc5983ma_init(&s_mag, &hspi2, MAG_CS_GPIO_Port, MAG_CS_Pin))
        USB_PRINTF("[ERROR] Mag init FAILED (ID 0x%02X, expected 0x%02X)\r\n", (unsigned)s_mag.product_id,
                   (unsigned)MMC5983MA_PRODUCT_ID);
    else if (!mmc5983ma_configure(&s_mag, &mag_cfg))
        USB_PRINTF("[ERROR] Mag configure FAILED\r\n");
    else
        USB_PRINTF("[OK] Mag Initialized\r\n");
}

/* Servos to neutral and canards locked; halts if PWM cannot start. */
static void actuators_init(void)
{
    servo_t75_config_t servo_cfg = servo_t75_config_rocket_default();
    if (!servo_bank_t75_init(&s_servos, &htim3, &servo_cfg) || !canard_lock_init(&htim2))
        halt_forever("Servo / lock PWM init failed");

    if (s_safe_mode) {
        /* The canards may be deflected and moving in flight: neutral first, then lock. */
        servo_bank_t75_arm(&s_servos);
        osDelay(SAFE_NEUTRAL_SETTLE_MS);
        canard_lock_set_us(CANARD_LOCK_US_LOCKED);
        USB_PRINTF("[SAFE] Fault reset: canards neutral and locked, control off until reset\r\n");
        return;
    }

    canard_lock_set_us(CANARD_LOCK_US_UNLOCKED);
    osDelay(3000);
    canard_lock_set_us(CANARD_LOCK_US_LOCKED);
    osDelay(50);

    servo_bank_t75_arm(&s_servos);
    USB_PRINTF("[OK] Servos armed (neutral), canards locked\r\n");
}

/* Waits (bounded) for the SD mount to resolve, reports it, and plays the startup
 * chime only if baro and SD are up (the IMU already is, or the task halted). */
static void report_sd_and_chime(void)
{
    if (s_safe_mode) return;
    const uint32_t t0 = osKernelGetTickCount();
    while (sd_log_state() == SD_LOG_MOUNTING && osKernelGetTickCount() - t0 < SD_MOUNT_WAIT_MS) osDelay(50);

    const sd_log_state_t sd = sd_log_state();
    switch (sd) {
        case SD_LOG_RUNNING:      USB_PRINTF("[LOG] writing %s\r\n", sd_log_filename()); break;
        case SD_LOG_MOUNT_FAILED: USB_PRINTF("[ERROR] SD mount failed: %s\r\n", sd_log_error()); break;
        case SD_LOG_OPEN_FAILED:  USB_PRINTF("[ERROR] SD log file open failed: %s\r\n", sd_log_error()); break;
        default:
            USB_PRINTF("[ERROR] SD still mounting after %lu s\r\n",
                       (unsigned long)(SD_MOUNT_WAIT_MS / 1000u));
            break;
    }

    if (s_baro_up && sd == SD_LOG_RUNNING) {
        Buzzer_PlayMelody(STARTUP_CHIME, STARTUP_CHIME_LEN);
        USB_PRINTF("[OK] Startup chime played\r\n");
    } else {
        USB_PRINTF("[WARN] No startup chime: pad error code follows\r\n");
    }
}

/* -- Pad health -- */

static pad_health_t pad_health(void)
{
    const flight_core_health_t core = flight_core_health(&s_core);
    return (pad_health_t){
        .imu  = core.imu,
        .baro = core.baro,
        .mag  = core.mag,
        .sd   = sd_log_state() == SD_LOG_RUNNING,
    };
}

/* Ready: calibrated, pad datum set, every unit the flight needs up, not in safe mode. */
static bool s_ready;
static uint32_t s_ready_ms;

static const char *not_ready_reason(const pad_health_t *h)
{
    return pad_not_ready_reason(s_core.est.calib.done, s_core.datum.set, h);
}

/* Console line on every ready edge; the ready tone restarts on each rise. */
static void update_ready(const pad_health_t *h)
{
    const char *reason = not_ready_reason(h);
    const bool ready   = !s_safe_mode && reason == NULL;
    if (ready && !s_ready) {
        s_ready_ms = osKernelGetTickCount();
        USB_PRINTF("[READY] Calibrated, pad datum set, %s\r\n",
                   h->mag ? "all units up" : "magnetometer down (heading drifts)");
    } else if (!ready && s_ready) {
        USB_PRINTF("[WARN] Not ready: %s\r\n", reason ? reason : "safe mode");
    }
    s_ready = ready;
}

/* [WARN] / [OK] on every unit health edge after the grace period. */
static void report_health_edges(const pad_health_t *h)
{
    static pad_health_t prev;
    static bool have_prev;
    if (s_loop_counter < PAD_CODE_GRACE) return;
    const struct
    {
        const char *name;
        bool now, before;
    } units[] = {
        {"imu", h->imu, prev.imu},
        {"baro", h->baro, prev.baro},
        {"sd", h->sd, prev.sd},
        {"mag", h->mag, prev.mag},
    };
    if (have_prev)
        for (size_t i = 0; i < sizeof units / sizeof units[0]; i++)
            if (units[i].now != units[i].before)
                USB_PRINTF(units[i].now ? "[OK] %s recovered\r\n" : "[WARN] %s FAIL\r\n", units[i].name);
    prev      = *h;
    have_prev = true;
}

/* Pad buzzer patterns in STANDBY; silent in every other state. */
static void pad_buzzer_tick(const pad_health_t *h)
{
    const uint32_t now_ms     = osKernelGetTickCount();
    const pad_tone_input_t in = {
        .safe_mode      = s_safe_mode,
        .code           = pad_error_code(h),
        .ready          = s_ready,
        .ms_since_ready = now_ms - s_ready_ms,
    };
    if (s_core.sm.state == FLIGHT_STATE_STANDBY && s_loop_counter >= PAD_CODE_GRACE &&
        pad_tone_on(&in, now_ms))
        Buzzer_On();
    else
        Buzzer_Off();
}

static const char *ok_fail(bool ok) { return ok ? "OK" : "FAIL"; }

static const char *gnss_fix_name(const gnss_fix_t *g)
{
    if (g->link == GNSS_LINK_STARTING) return "START";
    if (g->link == GNSS_LINK_FAILED) return "LINK_FAIL";
    switch (g->pvt.fix_type) {
        case UBX_FIX_2D:      return "2D";
        case UBX_FIX_3D:      return "3D";
        case UBX_FIX_GNSS_DR: return "3D+DR";
        default:              return "NOFIX";
    }
}

static void print_health(const pad_health_t *h)
{
    const char *reason = not_ready_reason(h);
    if (s_safe_mode)
        USB_PRINTF("[HEALTH] SAFE");
    else if (reason != NULL)
        USB_PRINTF("[HEALTH] NOT_READY(%s)", reason);
    else
        USB_PRINTF("[HEALTH] READY");

    const sd_log_state_t sd = sd_log_state();
    USB_PRINTF(" imu=%s baro=%s mag=%s", ok_fail(h->imu), ok_fail(h->baro), ok_fail(h->mag));
    if (sd == SD_LOG_RUNNING)
        USB_PRINTF(" sd=OK file=%s", sd_log_filename());
    else
        USB_PRINTF(" sd=%s", sd == SD_LOG_MOUNTING ? "MOUNTING" : sd_log_error());
    USB_PRINTF(" gnss=%s sv=%u datum=%s spi_err=%lu gnss_err=%lu", gnss_fix_name(&s_gnss),
               (unsigned)s_gnss.pvt.num_sv, s_core.datum.set ? "SET" : "UNSET",
               (unsigned long)(s_imu.dev.errors + s_baro.dev.errors + s_mag.dev.errors),
               (unsigned long)s_gnss.errors);

    if (s_have_prev_fault) {
        const fault_record_t *f = &s_prev_fault;
        USB_PRINTF(" fault=%s", fault_record_kind_name(f->kind));
        if (f->kind == FAULT_RECORD_STACK)
            USB_PRINTF(" task=%s", f->file ? f->file : "?");
        else if (f->file != NULL)
            USB_PRINTF(" at=%s:%lu", f->file, (unsigned long)f->line);
        else if (f->kind != FAULT_RECORD_WATCHDOG)
            USB_PRINTF(" pc=0x%08lx lr=0x%08lx", (unsigned long)f->pc, (unsigned long)f->lr);
    }
    USB_PRINTF("\r\n");
}

/* -- Per-tick steps, in loop order -- */

/* IMU at the loop rate, re-initialising a part that stopped answering. A failed
 * read leaves the previous sample in place; the return value tells the estimator
 * not to integrate it again. */
static bool read_imu(void)
{
    if (!imu_reinit_step() && iim42653_read(&s_imu, &s_fd.imu_sample)) {
        s_imu_fail_streak = 0;
        return true;
    }

    s_imu_fail_streak++;
    /* Printing costs real loop time, so report the onset and then at most once a second. */
    if (s_imu_fail_streak == 1u || s_imu_fail_streak % SEC_TO_TICKS(1.0f) == 0u)
        USB_PRINTF("[WARN] IMU read failed (streak %lu)\r\n", (unsigned long)s_imu_fail_streak);
    if (s_imu_fail_streak >= IMU_REINIT_AFTER &&
        (s_imu_fail_streak - IMU_REINIT_AFTER) % IMU_REINIT_EVERY == 0u && s_imu_reinit == IMU_REINIT_IDLE)
        imu_reinit_start();
    return false;
}

/* A failed read leaves the previous sample in place; flight_core judges a new one. */
static bool read_mag(void)
{
    return s_loop_counter % FLIGHT_CORE_MAG_POLL_TICKS == 0 && mmc5983ma_read(&s_mag, &s_fd.mag_sample);
}

/* One ms5611_update state per call; true when a sample was published into s_fd this tick. */
static bool poll_baro(void)
{
    if (s_loop_counter % FLIGHT_CORE_BARO_POLL_TICKS != 0) return false;
    ms5611_update(&s_baro);
    return ms5611_take(&s_baro, &s_fd.baro_sample);
}

static flight_core_input_t build_core_input(bool imu_ok, bool mag_new, bool baro_new)
{
    flight_core_input_t in = {.imu_ok = imu_ok, .mag_new = mag_new, .baro_new = baro_new};
    for (int i = 0; i < 3; i++) {
        in.accel_mps2[i] = s_fd.imu_sample.accel_mps2[i];
        in.gyro_rads[i]  = s_fd.imu_sample.gyro_rads[i];
        in.mag_ut[i]     = s_fd.mag_sample.field_ut[i];
    }
    const ms5611_sample_t *b = &s_fd.baro_sample;
    in.baro_pressure_pa      = b->pressure_pa;
    in.baro_temp_c           = b->temperature_c;
    in.baro_dt_s             = b->dt_s;
    return in;
}

/* Console, camera and log-cutoff notice for a flight-state change made by this tick. */
static void report_state_change(void)
{
    /* Prints are off in flight; back on the pad they resume first so the
     * transition line itself goes out. */
    if (s_core.sm.state == FLIGHT_STATE_STANDBY) print_flag = true;

    USB_PRINTF("[STATE] -> %s | Az=%.1f m/s2  Alt=%.1f m  BaroVelZ=%.2f m/s\r\n",
               flight_state_name(s_core.sm.state), (double)s_core.est.acc_original[BODY_AXIS_ROLL],
               (double)s_core.est.pos[2], (double)s_core.sm.baro_vel_z);
    if (s_core.sm.state == FLIGHT_STATE_STANDBY)
        USB_PRINTF("[STATE] false launch #%lu - no climb on baro or IMU\r\n",
                   (unsigned long)s_core.sm.false_launch_count);

    if (s_core.sm.state != FLIGHT_STATE_STANDBY) {
        print_flag = false;
        camera_set_enabled(true);
    }
}

/* Canard commands to the servos (per-channel sign: AIRFRAME_CANARD_SERVO_SIGN) and the lock. */
static void drive_actuators(const flight_core_output_t *out)
{
    for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; i++)
        servo_bank_t75_set_angle_deg(&s_servos, i, out->fin_cmd_rad[i] * RAD2DEG);
    servo_bank_t75_tick(&s_servos, CONTROL_TICK_MS);
    canard_lock_set_us(out->lock_open ? CANARD_LOCK_US_UNLOCKED : CANARD_LOCK_US_LOCKED);
}

static bool log_due(void)
{
    if (s_core.sm.mission_complete) return false;
    return (s_core.sm.state == FLIGHT_STATE_STANDBY) ? (s_loop_counter % LOG_INTERVAL_STANDBY == 0)
                                                     : (s_loop_counter % LOG_INTERVAL_FLIGHT == 0);
}

static void fill_log_record(log_record_t *rec, const flight_core_output_t *out)
{
    const attitude_t *est        = &s_core.est;
    const att_ctrl_t *ctrl       = &s_core.ctrl;
    *rec                         = (log_record_t){0};
    rec->tick_ms                 = osKernelGetTickCount();
    rec->flight_state            = (uint8_t)s_core.sm.state;
    rec->ctrl_phase              = (uint8_t)att_ctrl_reported_phase(ctrl);
    rec->ctrl_arm                = (uint8_t)s_core.arm.state;
    const iim42653_sample_t *imu = &s_fd.imu_sample;
    rec->flags =
        (uint8_t)((imu->accel_clipped ? LOG_FLAG_ACCEL_CLIPPED : 0u) |
                  (imu->gyro_clipped[0] ? LOG_FLAG_GYRO_CLIPPED_X : 0u) |
                  (imu->gyro_clipped[1] ? LOG_FLAG_GYRO_CLIPPED_Y : 0u) |
                  (imu->gyro_clipped[2] ? LOG_FLAG_GYRO_CLIPPED_Z : 0u) |
                  (est->rate_fresh ? LOG_FLAG_RATE_FRESH : 0u) | (s_gnss.fix_valid ? LOG_FLAG_GNSS_FIX : 0u) |
                  (out->lock_open ? LOG_FLAG_LOCK_OPEN : 0u) |
                  (s_core.sm.launch_confirmed ? LOG_FLAG_LAUNCH_CONFIRMED : 0u));
    for (int i = 0; i < 3; i++) {
        rec->pos_m[i]        = est->pos[i];
        rec->vel_mps[i]      = est->vel[i];
        rec->acc_mps2[i]     = est->acc[i];
        rec->ang_vel_rads[i] = est->ang_vel[i];
        /* Before the axis remap: the one thing a log cannot re-derive if the remap is wrong. */
        rec->accel_raw_mps2[i]    = imu->accel_raw_mps2[i];
        rec->gyro_raw_rads[i]     = imu->gyro_raw_rads[i];
        rec->mag_raw_ut[i]        = s_fd.mag_sample.field_raw_ut[i];
        rec->ctrl_rate_sp_rads[i] = ctrl->rate_sp[i];
    }
    for (int i = 0; i < 2; i++) {
        rec->ctrl_tilt_sp_rad[i]   = ctrl->sp.s[i];
        rec->ctrl_tilt_meas_rad[i] = ctrl->tilt_meas[i];
    }
    for (uint8_t i = 0; i < SERVO_T75_FIN_COUNT; i++) {
        rec->ctrl_fin_cmd_rad[i] = out->fin_cmd_rad[i];
        rec->ctrl_fin_us[i]      = servo_bank_t75_current_pulse_us(&s_servos, i);
    }
    rec->q[0]          = est->q.w;
    rec->q[1]          = est->q.x;
    rec->q[2]          = est->q.y;
    rec->q[3]          = est->q.z;
    rec->baro_alt_m    = s_core.baro_alt_m;
    rec->baro_press_pa = s_core.baro_pressure_pa;
    rec->baro_temp_c   = s_core.baro_temp_c;
    rec->qbar_pa       = s_core.qbar_pa;
    rec->false_launch_count =
        (uint8_t)(s_core.sm.false_launch_count > 255u ? 255u : s_core.sm.false_launch_count);
    rec->gyro_bias_n = est->gyro_bias_n;

    /* Non-blocking; a contended read keeps the previous snapshot. */
    (void)gnss_get_fix(&s_gnss);
    rec->gnss_num_sv   = s_gnss.pvt.num_sv;
    rec->gnss_lat_1e7  = s_gnss.pvt.lat_1e7;
    rec->gnss_lon_1e7  = s_gnss.pvt.lon_1e7;
    rec->gnss_h_msl_mm = s_gnss.pvt.h_msl_mm;
    memcpy(rec->gnss_ned_m, s_gnss.ned_m, sizeof rec->gnss_ned_m);
    memcpy(rec->gnss_vel_ned_mps, s_gnss.pvt.vel_ned_mps, sizeof rec->gnss_vel_ned_mps);
    rec->spi_errors  = s_imu.dev.errors + s_baro.dev.errors + s_mag.dev.errors;
    rec->gnss_errors = s_gnss.errors;
}

/* Achieved loop rate, overruns, longest loop body, attitude. */
static void print_telemetry(const float eul[3])
{
    uint32_t now_ms  = osKernelGetTickCount();
    uint32_t span    = now_ms - s_last_report_ms;
    s_last_report_ms = now_ms;

    USB_PRINTF("[TLM] %s %.0f Hz ovr=%lu busy=%lu us | ", flight_state_name(s_core.sm.state),
               span ? (1000.0 * TELEMETRY_INTERVAL / (double)span) : 0.0, (unsigned long)s_overrun_count,
               (unsigned long)(s_busy_max_cycles / CYCLES_PER_US));
    s_busy_max_cycles = 0;
    print_attitude_deg(eul);
}

/* Pad status: log counters, health and the learned biases. */
static void print_pad_status(const pad_health_t *h)
{
    const attitude_t *est = &s_core.est;
    uint32_t log_dropped, log_errors;
    log_stats(&log_dropped, &log_errors);
    USB_PRINTF("[LOG] dropped=%lu errors=%lu\r\n", (unsigned long)log_dropped, (unsigned long)log_errors);
    print_health(h);
    USB_PRINTF("[BIAS] BaroAlt=%.1f m  AccBias=[%.3f,%.3f,%.3f]"
               "  GyroBias=[%.4f,%.4f,%.4f] deg/s n=%lu still=%.1f s\r\n",
               (double)s_core.baro_alt_m, (double)est->acc_bias_w[0], (double)est->acc_bias_w[1],
               (double)est->acc_bias_w[2], (double)(est->gyro_bias[0] * RAD2DEG),
               (double)(est->gyro_bias[1] * RAD2DEG), (double)(est->gyro_bias[2] * RAD2DEG),
               (unsigned long)est->gyro_bias_n, (double)((float)est->still_ticks * CONTROL_DT_S));
}

/* -- Flight Task -- */
void StartFlightTask(void *argument)
{
    (void)argument;
    MX_USB_DEVICE_Init();

    s_have_prev_fault = fault_record_take(&s_prev_fault);
    s_safe_mode       = s_have_prev_fault;
    timestamp_init();
    if (s_safe_mode)
        actuators_init();
    else
        osDelay(BOOT_CONSOLE_WAIT_MS);

    USB_PRINTF("[BOOT] ACS5 flight task starting\r\n");
    report_previous_fault();

    sensors_init();
    if (!s_safe_mode) actuators_init();

#ifdef ACS5_SERVO_BENCH
    /* Separate build so the bench sequence cannot exist in flight firmware. */
    run_servo_bench(&s_servos);
#endif

    camera_set_enabled(false);
    USB_PRINTF("[OK] Cameras OFF (SPLIT V3 MOSFET low)\r\n");

    Buzzer_Init(&htim15);
    report_sd_and_chime();

    flight_core_init(&s_core);
    if (s_safe_mode) flight_core_inhibit_control(&s_core);

    USB_PRINTF("[BOOT] Gravity calibration starting (%d samples = %.0f s)\r\n", s_core.est.cfg.n_calib,
               (double)((float)s_core.est.cfg.n_calib / CONTROL_LOOP_HZ));
    USB_PRINTF("[BOOT] Entering main loop @ %.0f Hz (STANDBY)\r\n", (double)CONTROL_LOOP_HZ);

    uint32_t wake_time = osKernelGetTickCount();
    s_last_report_ms   = wake_time;
    watchdog_start(WATCHDOG_TIMEOUT_MS);

    for (;;) {
        watchdog_kick();
        const uint32_t body_start = timestamp_cycles();

        const bool imu_ok            = read_imu();
        const bool mag_new           = read_mag();
        const bool baro_new          = poll_baro();
        const flight_core_input_t in = build_core_input(imu_ok, mag_new, baro_new);

        const flight_state_t prev_state = s_core.sm.state;
        flight_core_output_t out;
        flight_tick(&s_core, &in, &out);

        if (s_core.sm.state != prev_state) report_state_change();
        drive_actuators(&out);

        const bool do_log       = log_due();
        const bool do_telemetry = (s_loop_counter % TELEMETRY_INTERVAL == 0);
        if (do_log) {
            log_record_t rec;
            fill_log_record(&rec, &out);
            log_publish(&rec);
        }

        if (s_loop_counter % HEARTBEAT_INTERVAL == 0) HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);
        if (do_telemetry) {
            float eul[3];
            attitude_euler(&s_core.est, eul);
            print_telemetry(eul);
        }

        const pad_health_t health = pad_health();
        /* First report once baro and mag have had their grace period. */
        if (s_loop_counter == PAD_CODE_GRACE) print_health(&health);
        if (s_core.est.calib.done && !s_calib_reported) {
            s_calib_reported = true;
            USB_PRINTF("[CALIB] Done. |g|=%.3f m/s2 - filter is live.\r\n",
                       (double)s_core.est.calib.mag_mean);
            print_health(&health);
        }
        report_health_edges(&health);
        update_ready(&health);
        pad_buzzer_tick(&health);

        if (s_core.sm.state == FLIGHT_STATE_STANDBY && s_loop_counter > 0 &&
            s_loop_counter % PAD_STATUS_INTERVAL == 0)
            print_pad_status(&health);

        const uint32_t body_cycles = timestamp_cycles() - body_start;
        if (body_cycles > s_busy_max_cycles) s_busy_max_cycles = body_cycles;
        s_loop_counter++;
        wake_time += CONTROL_TICK_MS;
        /* Signed compare so the count stays right across the tick-count wrap. */
        if ((int32_t)(osKernelGetTickCount() - wake_time) >= 0) s_overrun_count++;
        osDelayUntil(wake_time);
    }
}
