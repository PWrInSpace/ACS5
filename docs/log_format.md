# Flight log format

The SD task writes `LOG_NNN.BIN` to the card root, numbered one past the highest
existing log (001–999), so the highest number is the latest boot. It never
overwrites a file: with `LOG_999.BIN` on the card, or when the card root cannot
be read, no log is written (buzzer code 3).
Decode it on a PC:

```bash
python3 tools/decode_log.py LOG_001.BIN -o LOG_001.csv
```

The decoder prints the record count, the records missing by sequence number, the
backward sequence jumps, the records of earlier boots it skipped, the corrupt bytes it skipped and the unwritten bytes after
the last record. It exits 1 when the file holds no valid record and 2 when a file
cannot be read or written.

## File

- A sequence of fixed-size records, 254 bytes each, little-endian, no file header.
- The file is preallocated (32 MB, contiguous) when opened, so its size on the card
  is not the amount logged. The never-written tail holds whatever the card held, so
  the decoder does not stop at it: it scans the whole file for valid records
  (`magic`, `version`, `size` and CRC all match) and counts the bytes after the last
  one as unwritten. Valid records of an earlier boot in that tail carry another
  `boot_id` than the first record; the decoder skips them.
- A corrupt record is skipped up to the next valid record.

## Rates

| Flight state | One record every |
|---|---|
| STANDBY | 240 ms |
| any other, until `mission_complete` | 8 ms |

Records travel through a 64-record queue. When the card stalls longer than the
queue covers, records are dropped: `seq` skips and `log_dropped` counts them.

## Record (`log_record_t`, version 5)

Defined in `Core/Inc/log/log_record.h`; `tools/decode_log.py` mirrors it and reads
version 5 only and names the version it found in a file of older records.

| Offset | Type | Field | Unit / meaning |
|---|---|---|---|
| 0 | u32 | `magic` | `0x474C3541` |
| 4 | u16 | `version` | 5 |
| 6 | u16 | `size` | 254 |
| 8 | u32 | `seq` | consecutive per record published, dropped ones included |
| 12 | u32 | `boot_id` | random per boot; tells this boot's records from older ones on the card |
| 16 | u32 | `tick_ms` | RTOS tick |
| 20 | u8 | `flight_state` | 0 STANDBY, 1 ACCELERATION, 2 FREE_FLIGHT, 3 FALLING, 4 RECOVERY |
| 21 | u8 | `ctrl_phase` | `att_ctrl_phase_t`: 0 IDLE, 1 VERTICAL, 2 TILT, 3 HOLD, 4 RETURN, 5 ABORT, 6 ROLL_HOLD |
| 22 | u8 | `ctrl_arm` | `ctrl_arm_state_t`: 0 PREARM, 1 ARMED, 2 SPENT |
| 23 | u8 | `flags` | bit 0 GNSS fix, 1 accel clipped, 2–4 gyro X/Y/Z clipped (chip axes), 5 rate measured this tick, 6 canard lock commanded open, 7 launch confirmed (`flight_sm_t.launch_confirmed`) |
| 24 | f32[3] | `pos_m` | world, pad origin, m |
| 36 | f32[3] | `vel_mps` | m/s |
| 48 | f32[3] | `acc_mps2` | world, gravity removed, m/s² |
| 60 | f32[4] | `q` | attitude quaternion, body → world, (w, x, y, z) |
| 76 | f32[3] | `ang_vel_rads` | body rates, gyro bias removed, rad/s |
| 88 | f32[3] | `accel_raw_mps2` | chip axes, before the board remap |
| 100 | f32[3] | `gyro_raw_rads` | chip axes |
| 112 | f32[3] | `mag_raw_ut` | chip axes, µT |
| 124 | f32 | `baro_alt_m` | above the pad datum |
| 128 | f32 | `baro_press_pa` | Pa |
| 132 | f32 | `baro_temp_c` | die temperature, °C |
| 136 | f32[2] | `ctrl_tilt_sp_rad` | tilt setpoint vector, world (x, y): direction the nose leans, magnitude the angle of body +Z from world up, rad |
| 144 | f32[2] | `ctrl_tilt_meas_rad` | measured tilt vector, same convention, rad |
| 152 | f32[3] | `ctrl_rate_sp_rads` | body X (pitch), Y (yaw), Z (roll) rate setpoints, rad/s |
| 164 | f32[4] | `ctrl_fin_cmd_rad` | canard i deflection commanded by the controller, after its slew limit, rad; sign as in `docs/aero_format.md` |
| 180 | u16[4] | `ctrl_fin_us` | canard i servo pulse after the servo slew limit, µs |
| 188 | f32 | `qbar_pa` | dynamic pressure fed to the controller this tick, Pa; 0 = unknown |
| 192 | u8 | `gnss_num_sv` | satellites used |
| 193 | u8 | `false_launch_count` | launches undone by the baro/IMU check (saturates at 255) |
| 194 | f32[3] | `gnss_ned_m` | from the pad datum, Down positive |
| 206 | f32[3] | `gnss_vel_ned_mps` | Down positive |
| 218 | i32 | `gnss_lat_1e7` | deg × 1e7 |
| 222 | i32 | `gnss_lon_1e7` | deg × 1e7 |
| 226 | i32 | `gnss_h_msl_mm` | mm |
| 230 | u32 | `gyro_bias_n` | pad samples behind the gyro bias |
| 234 | u32 | `log_dropped` | records lost to a full queue so far |
| 238 | u32 | `log_errors` | SD write/sync failures so far |
| 242 | u32 | `spi_errors` | sensor-bus (IMU, baro, mag) transfers the SPI HAL failed so far |
| 246 | u32 | `gnss_errors` | GNSS bring-up failures, silence re-inits and UART receive errors so far |
| 250 | u32 | `crc32` | CRC-32 (zlib) over bytes 0–249 |

## CSV columns

`tools/decode_log.py` writes one row per record. Column names end in their unit.

| Columns | Record field | Unit / meaning |
|---|---|---|
| `seq`, `boot_id`, `tick_ms` | same | as above |
| `t_s` | `tick_ms` | s |
| `state` | `flight_state` | `STANDBY`, `ACCEL`, `FREE_FLT`, `FALLING`, `RECOVERY` |
| `ctrl_phase`, `ctrl_arm` | same | phase and arm-state names as above |
| `gnss_fix`, `accel_clipped`, `gyro_clipped_x/y/z`, `rate_fresh`, `lock_open`, `launch_confirmed` | `flags` bits 0–7 | 0 / 1 |
| `pos_{x,y,z}_m`, `vel_{x,y,z}_mps`, `acc_{x,y,z}_mps2` | `pos_m`, `vel_mps`, `acc_mps2` | m, m/s, m/s² |
| `q_w`, `q_x`, `q_y`, `q_z` | `q` | |
| `eul_{x,y,z}_deg` | from `q` | ZYX Euler angles, deg; `eul_z` about body Z, the airframe roll axis |
| `roll_twist_deg` | from `q` | twist of the attitude about body Z, deg |
| `ang_vel_{x,y,z}_dps` | `ang_vel_rads` | deg/s |
| `accel_raw_{x,y,z}_mps2`, `gyro_raw_{x,y,z}_dps`, `mag_raw_{x,y,z}_ut` | `*_raw_*` | m/s², deg/s, µT |
| `baro_alt_m`, `baro_press_pa`, `baro_temp_c` | same | m, Pa, °C |
| `tilt_sp_{x,y}_deg`, `tilt_meas_{x,y}_deg` | `ctrl_tilt_sp_rad`, `ctrl_tilt_meas_rad` | deg |
| `rate_sp_{x,y,z}_dps` | `ctrl_rate_sp_rads` | deg/s |
| `fin_cmd_{0..3}_deg` | `ctrl_fin_cmd_rad` | deg |
| `fin_us_{0..3}` | `ctrl_fin_us` | µs |
| `qbar_pa` | same | Pa |
| `gnss_sv`, `false_launches` | `gnss_num_sv`, `false_launch_count` | count |
| `gnss_{n,e,d}_m`, `gnss_{vn,ve,vd}_mps` | `gnss_ned_m`, `gnss_vel_ned_mps` | m, m/s |
| `gnss_lat_1e7`, `gnss_lon_1e7`, `gnss_h_msl_mm` | same | deg × 1e7, mm |
| `gyro_bias_n`, `log_dropped`, `log_errors`, `spi_errors`, `gnss_errors` | same | count |

The simulator's `--csv` trace (`sim6dof`) uses the same names and units for the quantities both
files carry; its truth columns are listed in `docs/design.md#host-tests-and-simulator`.
