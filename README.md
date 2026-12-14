# ACS5 (ORC Meteor)

Flight computer firmware for the ORC Meteor board (STM32H725VGT6, FreeRTOS): a
3-axis canard attitude controller that pitches the rocket over during the motor
burn and returns it to vertical after burnout, with attitude estimation,
flight-phase detection, SD flight log and GNSS.

## Quick start

```bash
cmake --preset Release && cmake --build --preset Release        # firmware -> build/Release/ACS5.elf
bash test/host/run_tests.sh -LE slow                            # host tests, without the Monte Carlo
```

Flash over USB DFU (BOOT switch held at reset, see [Flash](#flash)), then open the console:
`picocom -b 115200 /dev/ttyACM0` (Linux; `COMx` on Windows). Under WSL2 attach the board first
from Windows with `usbipd attach --wsl --busid <id>` (`usbipd list` shows the id), once for DFU
(`0483:df11`) and again for the running firmware's CDC port. After a flight, decode the log:
`python3 tools/decode_log.py LOG_001.BIN -o LOG_001.csv`.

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

USB CDC console (any terminal, 115200): boot messages, then `[TLM]` telemetry
once a second — state, loop rate, overruns, longest loop body (`busy`), Euler
angles. `[HEALTH]` 1 s after the main loop starts and again at `[CALIB] Done`;
every 24 s on the pad: log counters (`[LOG] dropped/errors`), the `[HEALTH]` line
and gyro/accel bias (`[BIAS]`). A unit going down or coming back prints
`[WARN] <unit> FAIL` or `[OK] <unit> recovered`; `[READY]` is printed each time the
vehicle becomes ready and `[WARN] Not ready: <reason>` when it stops being ready.
Console output stops when the vehicle leaves STANDBY and resumes when it returns.

A HardFault, `Error_Handler`, a failed `configASSERT` or `assert()` and a task
stack overflow reset the MCU, and so does the watchdog if the flight loop stops
for 100 ms. The next boot prints `[FAULT] previous run: <kind> ...` with the
PC/LR, file:line or task name and starts in safe
mode, since the reset may have happened in flight: canards to neutral at once,
lock closed 0.5 s later, control off, sensors and log running. The reset button
or a power cycle starts a normal boot.

## Pad status

Boot timeline, LEDs, buzzer codes and the `[HEALTH]` line, printable for the launch crew:
[docs/pad_checklist.md](docs/pad_checklist.md).

## Flight log

Card: microSD(HC), FAT32, up to 32 GB (exFAT is not enabled). Every boot opens a
new file; the highest number is the latest. Decode on a PC:

```bash
python3 tools/decode_log.py LOG_001.BIN -o LOG_001.csv
```

Format: `docs/log_format.md`.

## Board (ORC Meteor)

Pins, mechanics and the flight-build canard behaviour: [docs/hardware.md](docs/hardware.md).
Do not fly the flight build before the servo sign test (`docs/bench/servo_bench.md`) has filled
`AIRFRAME_CANARD_ROLL_POS_DEG` and `AIRFRAME_CANARD_SERVO_SIGN` and the controller
gains have been tuned in the simulator.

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

Cross-check against OpenRocket 24.12 and regenerating the CubeMX configuration: [docs/dev.md](docs/dev.md).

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

