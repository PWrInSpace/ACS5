# ACS5 (ORC Meteor)

Flight computer firmware for the ORC Meteor board (STM32H725VGT6, FreeRTOS): a
3-axis canard attitude controller that pitches the rocket over during the motor
burn and returns it to vertical after burnout, with attitude estimation,
flight-phase detection, SD flight log and GNSS.

## Prerequisites

| Tool | Used for |
|---|---|
| `arm-none-eabi-gcc` 13.2 with newlib | firmware |
| CMake ≥ 3.22, Ninja | all builds |
| host `gcc`, Python ≥ 3.10 | host tests, log decoder |
| `uv` | aerodynamic model (`tools/aero`), its tests and the simulator runs (skipped without it) |
| `dfu-util`, or an ST-Link with OpenOCD / STM32CubeProgrammer | flashing |
| STM32CubeMX 6.17 | only to change `ACS5.ioc` |

## Build

Flight image (`-O2`, LTO):

```bash
cmake --preset Release
cmake --build --preset Release   # -> build/Release/ACS5.elf
```

The `Debug` preset (`-O0 -g3`) is for the debugger only. Project sources build
with `-Wall -Wextra -Werror`.

## Flash

Read [Board (ORC Meteor)](#board-orc-meteor) before flashing the flight build: it drives the canards in flight
and must not fly before the servo sign test.

**USB DFU** (no programmer):

1. Hold the BOOT switch (BOOT0), press reset: the board enumerates as `0483:df11`.
2. Flash:
   ```bash
   arm-none-eabi-objcopy -O binary build/Release/ACS5.elf ACS5.bin
   dfu-util -a 0 -d 0483:df11 -s 0x08000000:leave -D ACS5.bin
   ```
3. Release the BOOT switch and press reset. USB does not come up after the `:leave` jump alone.
   A watchdog started before flashing also keeps running after the jump.

**ST-Link (SWD)**:

```bash
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
        -c "program build/Release/ACS5.elf verify reset exit"
```

For the servo bench build, flash `build/Bench/ACS5_bench.elf` the same way.

## Tests

```bash
bash test/host/run_tests.sh     # = cmake --preset host && build && ctest --preset host
bash test/host/run_tests.sh -LE slow   # arguments go to ctest; skips the Monte Carlo
```

Host unit tests for the platform-independent code (estimator, flight state
machine, arming, attitude controller, the flight tick, parsers, log format, sensor
math) plus the host simulator's plant tests, its open-loop cross-check against
`tools/aero`, closed-loop acceptance flights of `flight_tick` and the 500-run
Monte Carlo gate, built with ASan and UBSan except the Monte Carlo's own unsanitized
`sim6dof_fast`. The Monte Carlo is labelled `slow`; `-LE slow` (or `ctest --preset host-fast`)
skips it.

```bash
cmake --preset host-coverage && cmake --build --preset host-coverage
ctest --preset host-coverage            # then: gcovr -r . --filter Core/Src/ build/host-coverage
cmake --preset fuzz && cmake --build --preset fuzz     # clang; libFuzzer target for the UBX parser
python3 test/host/fuzz/make_corpus.py build/fuzz/corpus
build/fuzz/test/host/fuzz_ubx_parse -max_total_time=60 build/fuzz/corpus
```

CI (`.github/workflows/ci.yml`) builds Debug, Release and Bench, checks project C with
clang-format (`.clang-format`) and cppcheck, lints the Python, runs the tests without the
Monte Carlo on every push and with it on pull requests and nightly, publishes the gcov
coverage report of `Core/Src` and fuzzes the UBX parser for 60 s. `uvx pre-commit install`
runs the same format and lint checks before each commit (`.pre-commit-config.yaml`).

## Architecture

| Task | Rate | Does |
|---|---|---|
| flight (`tasks/flight_task.c`) | 500 Hz | IMU, baro, mag → `flight_tick` (attitude estimator → flight state machine → maneuver direction → arming → attitude controller) → canard servos and lock; publishes a log record every 8 ms in flight, 240 ms on the pad |
| SD log (`tasks/sd_log_task.c`) | on records | writes `LOG_NNN.BIN` to the card |
| GNSS (`tasks/gnss_task.c`) | 10 Hz | UART9 DMA → UBX NAV-PVT → `gnss_fix_t` |

| Directory (`Core/Inc`, `Core/Src`) | Contents | HAL |
|---|---|---|
| `filter/` | attitude estimator (Mahony backend) | no |
| `flight/` | `flight_tick` (one control tick, shared with the host simulator), flight state machine, arming, estimator input policy, baro datum | no |
| `control/` | attitude controller (pitch-over sequencer, tilt and rate loops), X-layout canard mixer, tilt setpoint, trapezoid profile, dynamic pressure, body axes | no |
| `log/` | binary log record | no |
| `utils/` | quaternions, loop rate, geodesy, timestamps, fault record | mostly no |
| `config/` | airframe parameters | no |
| `sensor_drivers/` | IIM-42653, MS5611, MMC5983MA, MAX-M10S ([GNSS notes](Core/Inc/sensor_drivers/gnss/README.md)), servos, SPI bus | yes (`*_math` files no) |
| `tasks/` | FreeRTOS task bodies | yes |

Design rationale too long for code comments: `docs/design.md`.

## Running it

USB CDC console (any terminal, 115200): boot messages, then telemetry at
12.5 Hz — state, loop rate, overruns, longest loop body (`busy`), Euler angles.
`[HEALTH]` 1 s after the main loop starts and again at `[CALIB] Done`; every
24 s on the pad: log counters (`[LOG] dropped/errors`), the `[HEALTH]` line and
gyro/accel bias (`[BIAS]`). Console output stops when the vehicle leaves
STANDBY and resumes when it returns.

A HardFault, `Error_Handler` or failed `configASSERT` resets the MCU, and so
does the watchdog if the flight loop stops for 100 ms. The next boot prints
`[FAULT] previous run: <kind> ...` with the PC/LR or file:line and starts in safe
mode, since the reset may have happened in flight: canards to neutral at once,
lock closed 0.5 s later, control off, sensors and log running. The reset button
or a power cycle starts a normal boot.

## Pad status

### Healthy boot

| Time after power-on | What happens |
|---|---|
| 0 s | LD2 on (SD mounting) |
| about 2 s | SD mounted, log file open: LD2 off, then toggles on every card sync |
| 8 s | console: `[BOOT] ACS5 flight task starting`, then `[OK]` per sensor |
| about 8 s | lock opens, 3 s later closes; `[OK] Servos armed (neutral), canards locked` |
| about 11 s | `[LOG] writing LOG_007.BIN`, startup chime (rising arpeggio), `[BOOT] Entering main loop` |
| about 12 s | first `[HEALTH]` line |
| 11 s to 31 s | gravity calibration; keep the vehicle still; ends with `[CALIB] Done` and `[HEALTH]` |
| about 31 s | with the pad datum set and every unit up: `[READY]` and a 1 s tone; the vehicle is ready to fly |

Telemetry runs from the main loop on; LD1 toggles with every telemetry line.

### LEDs

| LED | State | Meaning |
|---|---|---|
| LD1 (PA8) | blinking, about 6 times a second | flight loop running |
| LD1 | steady | flight loop not running (still booting, or halted: see console) |
| LD2 (PA4) | on solid | SD card mounting |
| LD2 | slow toggle | logging: each toggle is a sync to the card |
| LD2 | fast blink (5 Hz) | SD mount or log file open failed; no log this run |

### Buzzer

The startup chime plays only when the IMU, barometer and SD log are all up. A
single 1 s tone after calibration means ready (see Healthy boot). With a fault,
the board instead repeats an error code every 3 s while in STANDBY: N short beeps
for the first failing unit, most critical first. It never beeps outside STANDBY.

| Beeps | Fault |
|---|---|
| 1 | IMU: reads failing (re-init attempts every second) |
| 2 | barometer: init failed or no fresh sample |
| 3 | SD: not mounted or log file not open (also with `LOG_999.BIN` already on the card) |
| 4 | magnetometer: init failed, or no plausible sample for 1 s (dead, or \|B\| more than 30 % off its pad reference) |

No chime and no beeps: the IMU is dead and the flight loop is halted
(`[FATAL]` on the console).

### `[HEALTH]` line

```
[HEALTH] IMU OK BARO OK MAG FAIL SD LOG_007.BIN GNSS 3D sv=11 datum=SET spi_err=0 gnss_err=0
```

| Field | Values |
|---|---|
| `IMU`, `BARO`, `MAG` | `OK` / `FAIL`, as for the buzzer codes; IMU fails after 0.1 s of failed reads |
| `SD` | log file name, `MOUNTING`, or the FatFs error (`FR_NOT_READY`, ...) |
| `GNSS` | `START`, `LINK_FAIL`, `NOFIX`, `2D`, `3D`, `3D+DR`; `sv` satellites used |
| `datum` | `SET` once the barometer has a pad reference (required for arming) |
| `spi_err` | sensor-bus transfers that failed since boot (IMU, baro, mag) |
| `gnss_err` | GNSS bring-up failures, silence re-inits and UART errors since boot |
| `FAULT ...` | present only if the previous run ended in a fault: `HARDFAULT`, `ERROR_HANDLER`, `ASSERT` or `WATCHDOG`, then `file:line` or `pc=`/`lr=` |

`spi_err` and `gnss_err` are also logged in every record.

## Flight log

Card: microSD(HC), FAT32, up to 32 GB (exFAT is not enabled). Every boot opens a
new file; the highest number is the latest. Decode on a PC:

```bash
python3 tools/decode_log.py LOG_001.BIN -o LOG_001.csv
```

Format: `docs/log_format.md`.

## Board (ORC Meteor)

| Function | Pins |
|---|---|
| IMU / baro / mag | SPI2 (PB13–15), CS PD13 / PD10 / PD8 |
| SD card | SDMMC1, detect PD1 |
| LEDs | PA8 / PA4 |
| Buzzer | PE5, TIM15 |
| GNSS (on-board MAX-M10S) | UART9: PD15 TX, PD14 RX; reset PC6 |
| Cameras (SPLIT V3) | PC1 MOSFET, HIGH = on; on at STANDBY → ACCELERATION |
| Servos / lock | TIM3 CH1–4 (PA6/PA7/PB0/PB1 = J4 CH5..CH2) / TIM2_CH1 (PA5 = J4 CH6) |

J4 CH1 has no MCU pin on this board revision.

The flight build keeps the lock closed on the pad, opens it at launch detection,
holds the roll rate with the canards once the lock has cleared and the rocket is
above the altitude floor, and flies the full maneuver once the controller arms,
about 1 s after launch detection.
Do not fly it before the servo sign test (`docs/bench/servo_bench.md`) has filled
`AIRFRAME_CANARD_ROLL_POS_DEG` and `AIRFRAME_CANARD_SERVO_SIGN` and the controller
gains have been tuned in the simulator.

The GPS sheet nets `TX4/RX4` (module TXD/RXD) reach PD14/PD15, UART9 AF11.
`TX6/RX6` on PE7/PE8 go to the external `UART6` port and are not configured.

### Mechanics

| Item | Value |
|---|---|
| Outline | 69 × 69 mm (measured), rounded corners, radius about 3 mm (estimated) |
| Mounting holes | 4, one per corner |
| Parts past the outline (estimated) | J4 header pins about 6 mm (CH1–CH6 edge); two power connectors about 2 mm (USB-C edge); microSD about 1 mm |
| Body axes | +Z out of the component side, toward the nose; +X toward the USB-C edge; +Y = Z × X |
| Mounting | across the airframe axis (component side forward) |
| Minimum airframe inner diameter | about 95 mm across the rounded corners, 97.6 mm with square corners |

Edge connectors: J4 servo header, USB-C, microSD, two SMA (one GNSS),
three camera ports, UART and I2C ports, terminal block, two pyro channels
(FIRE_1/FIRE_2), SWD header, BOOT switch, NRST button.

## Servo bench build

Cycles each canard through +10 / −10 / 0 deg (J4 CH2..CH5), then opens and
closes the lock (J4 CH6), printing each step over USB. Never runs the flight
loop — do not fly this build.

```bash
cmake --preset Bench
cmake --build --preset Bench    # -> build/Bench/ACS5_bench.elf
```

Procedure: `docs/bench/servo_bench.md`.

## Aerodynamic model

`tools/aero` (Python ≥ 3.12, [uv](https://docs.astral.sh/uv/)) computes the
rocket's aerodynamic coefficients (Barrowman, Niskanen), drag and mass properties
from `tools/aero/rockets/*.toml` and a RASP motor file, flies the design checks
(static margin, coast, canard authority) and exports the model for the host
simulator:

```bash
uv run --project tools/aero acs5-aero build tools/aero/rockets/nominal.toml -o build/aero/nominal.aero
```

`build` prints the check report with each threshold. If the design fails a check —
including flying above Mach 0.8, the limit of the model — it exits 1. If an input
file is invalid or the flight leaves the model's domain, it exits 2. In both cases
it writes nothing and removes an earlier output file, so a stale model is never
left behind. `acs5-aero report <rocket.toml>` prints the report only. File formats:
`docs/rocket_format.md` (input) and `docs/aero_format.md` (output). Tests (also run by `test/host/run_tests.sh`):

```bash
uv run --directory tools/aero pytest
uv run --directory tools/aero ruff check . ../decode_log.py ../../test/host         # lint
uv run --directory tools/aero ruff format . ../decode_log.py ../../test/host        # format
uv run --directory tools/aero mypy src tests ../decode_log.py ../../test/host  # strict typing
```

Cross-check against OpenRocket 24.12 (needs Java 17+; not part of the test run above):
`acs5_aero.ork.write_ork` writes the rocket as an `.ork` file, and the `openrocket`
tests compare launch mass and CG, CNα and CP at Mach 0.3, drag coefficients and
the simulated burnout speed and apogee with this model. The jar is read from
`ACS5_OPENROCKET_JAR`, by default `~/.cache/acs5/OpenRocket-24.12.jar`
(release asset of [openrocket/openrocket](https://github.com/openrocket/openrocket/releases/tag/release-24.12)):

```bash
mkdir -p ~/.cache/acs5
curl -L -o ~/.cache/acs5/OpenRocket-24.12.jar \
  https://github.com/openrocket/openrocket/releases/download/release-24.12/OpenRocket-24.12.jar
uv run --directory tools/aero --group openrocket pytest -m openrocket
```

Without the jar these tests are skipped.

## Simulator

`sim6dof` flies the exported model in 6DOF. It is built by the host preset (see Tests):

```bash
build/host-tests/test/host/sim6dof --aero build/aero/nominal.aero --closed-loop --check-nominal
build/host-tests/test/host/sim6dof --help      # options and exit codes (0 ok, 1 check failed, 2 input error, 3 plant error)
```

`--closed-loop` runs `flight_tick` on modelled sensors and servos; `--open-loop`
holds the canards at zero. Model, outputs and acceptance criteria:
[docs/design.md](docs/design.md#host-tests-and-simulator). The Monte Carlo:

```bash
uv run --project tools/aero acs5-aero mc --aero build/aero/nominal.aero
```

`--sim` defaults to `build/host-tests/test/host/sim6dof` and `-o` to `build/mc`. It exits 1
when a share falls below the acceptance table; with fewer than 500 runs (`--runs`) the
result is exploratory and not gated. `build/mc/results.csv` holds every run's outputs and its drawn
dispersion (`disp_*` columns); the `.disp` files of failed runs stay next to it.

## Changing the CubeMX configuration

Peripheral setup lives in `ACS5.ioc`. Edit it in STM32CubeMX and regenerate;
project code inside generated files sits in `USER CODE` blocks, which CubeMX
keeps. Headless regeneration:

```bash
printf 'config load %s\nproject generate\nexit\n' "$PWD/ACS5.ioc" > gen.txt
~/STM32CubeMX/STM32CubeMX -q gen.txt
```

Check `git diff` afterwards: CubeMX may rewrite the linker script with CRLF line
endings; the project's copy carries the `.dma_buf` and `.noinit` sections.
