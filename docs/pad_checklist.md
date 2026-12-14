# Pad status

## Healthy boot

| Time after power-on | What happens |
|---|---|
| 0 s | LD2 on (SD mounting) |
| about 2 s | SD mounted, log file open: LD2 off, then toggles on every card sync |
| 8 s | console: `[BOOT] ACS5 flight task starting`, then `[OK]` per sensor |
| about 8 s | lock opens, 3 s later closes; `[OK] Servos armed (neutral), canards locked` |
| about 11 s | `[LOG] writing LOG_007.BIN`, startup chime (rising arpeggio), `[BOOT] Entering main loop` |
| about 12 s | first `[HEALTH]` line |
| 11 s to 31 s | gravity calibration; keep the vehicle still; ends with `[CALIB] Done` and `[HEALTH]` |
| about 31 s | with the pad datum set and every NO-GO unit up: `[READY]` and a 1 s tone, then a short chirp every 9 s; the vehicle is ready to fly |

`[TLM]` telemetry runs once a second from the main loop on; LD1 blinks with the loop.

## LEDs

| LED | State | Meaning |
|---|---|---|
| LD1 (PA8) | blinking, about 6 times a second | flight loop running |
| LD1 | steady | flight loop not running (still booting, or halted: see console) |
| LD2 (PA4) | on solid | SD card mounting |
| LD2 | slow toggle | logging: each toggle is a sync to the card |
| LD2 | fast blink (5 Hz) | SD mount or log file open failed; no log this run |

## Buzzer

The startup chime plays only when the IMU, barometer and SD log are all up. A
1 s tone after calibration means ready (see Healthy boot); while ready, a short
chirp follows every 9 s. With a fault the board repeats an error code every 3 s:
N short beeps for the first failing unit, most critical first. It never beeps
outside STANDBY.

| Beeps | Fault | Go/No-go |
|---|---|---|
| long + short | safe mode: the previous run ended in a fault (`[FAULT]` on the console); control is off until a reset or power cycle | NO-GO |
| 1 | IMU: reads failing (re-init attempts every second) | NO-GO |
| 2 | barometer: init failed or no fresh sample | NO-GO |
| 3 | SD: not mounted or log file not open (also with `LOG_999.BIN` already on the card) | NO-GO |
| 4 | magnetometer: init failed, or no plausible sample for 1 s (dead, or \|B\| more than 30 % off its pad reference) | GO: heading drifts; the ready chirp still plays |

The safe-mode code takes priority over the unit codes. No chime and no beeps:
the IMU is dead and the flight loop is halted (`[FATAL]` on the console).

## `[HEALTH]` line

```
[HEALTH] READY imu=OK baro=OK mag=FAIL sd=OK file=LOG_007.BIN gnss=3D sv=11 datum=SET spi_err=0 gnss_err=0
```

| Field | Values |
|---|---|
| verdict | `READY`; `NOT_READY(<reason>)` with the first of `calib`, `datum`, `imu`, `baro`, `sd`; `SAFE` after a fault reset |
| `imu`, `baro`, `mag` | `OK` / `FAIL`, as for the buzzer codes; IMU fails after 0.1 s of failed reads |
| `sd` | `OK` with `file=` the log name, `MOUNTING`, `NO_CARD`, `NOT_FAT32`, `CARD_FULL (delete old logs)`, or another FatFs error (`FR_DISK_ERR`, ...) |
| `gnss` | `START`, `LINK_FAIL`, `NOFIX`, `2D`, `3D`, `3D+DR`; `sv` satellites used |
| `datum` | `SET` once the barometer has a pad reference (required for arming) |
| `spi_err` | sensor-bus transfers that failed since boot (IMU, baro, mag) |
| `gnss_err` | GNSS bring-up failures, silence re-inits and UART errors since boot |
| `fault=` | present only if the previous run ended in a fault: `HARDFAULT`, `ERROR_HANDLER`, `ASSERT`, `STACK_OVERFLOW` or `WATCHDOG`, then `at=file:line`, `task=` or `pc=`/`lr=` |

`spi_err` and `gnss_err` are also logged in every record.
