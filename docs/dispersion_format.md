# Dispersion file (`.disp`)

A dispersion file states how one simulator run departs from the nominal rocket
of the `.aero` model and from a calm, vertical launch:

```bash
sim6dof --aero nominal.aero --closed-loop --dispersion run_17.disp
```

Without `--dispersion` the run is nominal. The reader is
`test/host/sim/dispersion.c`.

## Syntax

The lexical rules of the [`.aero` file](aero_format.md#syntax) apply: ASCII, LF
line endings, a newline after the last line, single spaces between fields, no
blank or comment lines, decimal reals.

```
acs5_dispersion <version>
<key> <real>
...
```

`version` is 1. Keys may come in any order; each appears at most once, and an
absent key keeps its nominal value. An unknown key or a value outside its range
is an error.

## Keys

Angles in degrees; azimuths are measured in world axes from +x toward +y.

| Key | Nominal | Range | Effect |
|---|---|---|---|
| `inertia_scale` | 1 | (0, 10] | multiplies `ixx_kgm2` and `iyy_kgm2` |
| `cd_scale` | 1 | (0, 10] | multiplies `cd_off` and `cd_on` |
| `canard_eff_scale` | 1 | (0, 10] | multiplies `canard_fin_cna` and `canard_roll_forcing`; canard roll damping unchanged |
| `canard_stall_deg` | model's | (0, 90] | replaces `canard_stall_deg` |
| `stability_shift_cal` | 0 | [−10, 10] | moves the CG toward the nose by this many reference diameters; the static margin grows by the same amount |
| `impulse_scale` | 1 | (0, 10] | multiplies the thrust |
| `burn_time_scale` | 1 | (0, 10] | stretches the mass table in time and divides the thrust by the same factor, keeping the impulse |
| `roll_interaction` | 0 | [−10, 10] | k_int, the tail roll moment as a multiple of the canard roll moment ([Roll](aero_format.md#roll)) |
| `tail_cant_deg` | 0 | [−10, 10] | cant common to every tail fin, positive like a canard deflection |
| `thrust_misalign_deg` | 0 | [0, 10] | thrust axis tilt from the body axis |
| `thrust_misalign_az_deg` | 0 | [−360, 360] | body azimuth the thrust axis tilts toward, from +X_b toward +Y_b |
| `rail_tilt_deg` | 0 | [0, 89] | rail tilt from vertical |
| `rail_azimuth_deg` | 0 | [−360, 360] | azimuth the rail leans toward |
| `pad_roll_deg` | 0 | [−360, 360] | body +X azimuth on a vertical rail |
| `wind_mps` | 0 | [0, 50] | steady wind speed |
| `wind_from_deg` | 0 | [−360, 360] | azimuth the wind blows from |
| `gust_intensity_mps` | 0 | [0, 20] | RMS of each gust component, closed loop only ([Gusts](design.md#closed-loop)) |
| `gyro_bias_x_dps`, `gyro_bias_y_dps`, `gyro_bias_z_dps` | 0 | [−5, 5] | constant gyro bias per body axis, closed loop only |
| `accel_noise_scale` | 1 | (0, 10] | multiplies the accelerometer noise, closed loop only |
| `imu_delay_ms` | 0 | [0, 4] | IMU sample age, rounded to whole 0.5 ms plant steps, closed loop only |
| `baro_fail_t_s` | never | [0, 1000] | time after ignition from which the barometer publishes nothing, closed loop only |
