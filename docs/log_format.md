# Flight log format

The SD task writes `LOG_NNN.BIN` (next free number, 001–999) to the card root.
Decode it on a PC:

```bash
python3 tools/decode_log.py LOG_001.BIN -o LOG_001.csv
```

The decoder prints the record count, the records missing by sequence number, the
backward sequence jumps, the corrupt bytes it skipped and the unwritten bytes after
the last record. It exits 1 when the file holds no valid record and 2 when a file
cannot be read or written.

## File

- A sequence of fixed-size records, 250 bytes each, little-endian, no file header.
- The file is preallocated (32 MB, contiguous) when opened, so its size on the card
  is not the amount logged. The never-written tail holds whatever the card held, so
  the decoder does not stop at it: it scans the whole file for valid records
  (`magic`, `version`, `size` and CRC all match) and counts the bytes after the last
  one as unwritten.
- A corrupt record is skipped up to the next valid record.

## Rates

| Flight state | One record every |
|---|---|
| STANDBY | 240 ms |
| any other, until `mission_complete` | 8 ms |

Records travel through a 64-record queue. When the card stalls longer than the
queue covers, records are dropped: `seq` skips and `log_dropped` counts them.

## Record (`log_record_t`, version 4)

Defined in `Core/Inc/log/log_record.h`; `tools/decode_log.py` mirrors it and reads
version 4 only and names the version it found in a file of older records.

| Offset | Type | Field | Unit / meaning |
|---|---|---|---|
| 0 | u32 | `magic` | `0x474C3541` |
| 4 | u16 | `version` | 4 |
| 6 | u16 | `size` | 250 |
| 8 | u32 | `seq` | consecutive per record published, dropped ones included |
| 12 | u32 | `tick_ms` | RTOS tick |
| 16 | u8 | `flight_state` | 0 STANDBY, 1 ACCELERATION, 2 FREE_FLIGHT, 3 FALLING, 4 RECOVERY |
| 17 | u8 | `ctrl_phase` | `att_ctrl_phase_t`: 0 IDLE, 1 VERTICAL, 2 TILT, 3 HOLD, 4 RETURN, 5 ABORT |
| 18 | u8 | `ctrl_arm` | `ctrl_arm_state_t`: 0 PREARM, 1 ARMED, 2 SPENT |
| 19 | u8 | `flags` | bit 0 GNSS fix, 1 accel clipped, 2–4 gyro X/Y/Z clipped (chip axes), 5 rate measured this tick, 6 canard lock commanded open, 7 launch confirmed (`flight_sm_t.launch_confirmed`) |
| 20 | f32[3] | `pos_m` | world, pad origin, m |
| 32 | f32[3] | `vel_mps` | m/s |
| 44 | f32[3] | `acc_mps2` | world, gravity removed, m/s² |
| 56 | f32[4] | `q` | attitude quaternion, body → world, (w, x, y, z) |
| 72 | f32[3] | `ang_vel_rads` | body rates, gyro bias removed, rad/s |
| 84 | f32[3] | `accel_raw_mps2` | chip axes, before the board remap |
| 96 | f32[3] | `gyro_raw_rads` | chip axes |
| 108 | f32[3] | `mag_raw_ut` | chip axes, µT |
| 120 | f32 | `baro_alt_m` | above the pad datum |
| 124 | f32 | `baro_press_pa` | Pa |
| 128 | f32 | `baro_temp_c` | die temperature, °C |
| 132 | f32[2] | `ctrl_tilt_sp_rad` | tilt setpoint vector, world (x, y): direction the nose leans, magnitude the angle of body +Z from world up, rad |
| 140 | f32[2] | `ctrl_tilt_meas_rad` | measured tilt vector, same convention, rad |
| 148 | f32[3] | `ctrl_rate_sp_rads` | body X (pitch), Y (yaw), Z (roll) rate setpoints, rad/s |
| 160 | f32[4] | `ctrl_fin_cmd_rad` | canard i deflection commanded by the controller, after its slew limit, rad; sign as in `docs/aero_format.md` |
| 176 | u16[4] | `ctrl_fin_us` | canard i servo pulse after the servo slew limit, µs |
| 184 | f32 | `qbar_pa` | dynamic pressure fed to the controller this tick, Pa; 0 = unknown |
| 188 | u8 | `gnss_num_sv` | satellites used |
| 189 | u8 | `false_launch_count` | launches undone by the baro/IMU check (saturates at 255) |
| 190 | f32[3] | `gnss_ned_m` | from the pad datum, Down positive |
| 202 | f32[3] | `gnss_vel_ned_mps` | Down positive |
| 214 | i32 | `gnss_lat_1e7` | deg × 1e7 |
| 218 | i32 | `gnss_lon_1e7` | deg × 1e7 |
| 222 | i32 | `gnss_h_msl_mm` | mm |
| 226 | u32 | `gyro_bias_n` | pad samples behind the gyro bias |
| 230 | u32 | `log_dropped` | records lost to a full queue so far |
| 234 | u32 | `log_errors` | SD write/sync failures so far |
| 238 | u32 | `spi_errors` | sensor-bus (IMU, baro, mag) transfers the SPI HAL failed so far |
| 242 | u32 | `gnss_errors` | GNSS bring-up failures, silence re-inits and UART receive errors so far |
| 246 | u32 | `crc32` | CRC-32 (zlib) over bytes 0–245 |

The CSV from the decoder names `state`, `ctrl_phase` and `ctrl_arm`, and converts angles
and rates to degrees (`tilt_sp_*_deg`, `tilt_meas_*_deg`, `rate_sp_*_dps`, `fin_cmd_*_deg`,
`ang_vel_*_dps`, `gyro_raw_*_dps`). After `q_w` … `q_z` it adds the ZYX Euler angles
`eul_x_deg`, `eul_y_deg`, `eul_z_deg` (`eul_z` about body Z, the airframe roll axis) and
`roll_twist_deg`, the twist of the attitude about body Z. Other columns keep the units above.
