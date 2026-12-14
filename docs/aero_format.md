# Aerodynamic model file (`.aero`)

`tools/aero` computes the aerodynamic coefficients and mass properties of a rocket
from its TOML description and writes them to a `.aero` file for the host
simulator:

```bash
uv run --project tools/aero acs5-aero build tools/aero/rockets/nominal.toml -o build/aero/nominal.aero
```

The writer is `write_aero` in `tools/aero/src/acs5_aero/export.py`; the reader that enforces
the rules below is the simulator's `test/host/sim/aero_file.c`.

## Conventions

- SI units; angles in degrees only in keys ending in `_deg`.
- Body axis **z_b** lies along the rocket axis and points to the nose (the
  firmware's body +Z). Roll rate p and roll moment L are positive right-handed
  about z_b.
- Axial positions (`*_x_*`, `length_m`) are measured from the nose tip, positive
  aft, that is along −z_b.
- Aerodynamic coefficients are referenced to `ref_area_m2` (S) and
  `ref_diameter_m` (d); slopes are per radian. q̄ = ½ρV² is the dynamic pressure,
  V the airspeed: force = q̄·S·C, moment = q̄·S·d·C.
- The model is linear: every `*_cna` is a normal-force slope at zero angle of attack.
  Canard lift saturates at `canard_stall_deg` of local angle; the simulator applies
  that limit.
- Coefficients exist only from Mach 0 to the last `mach` row. Interpolate linearly
  between rows; beyond the last row the model is undefined and the simulator must
  not extrapolate.
  The simulator computes Mach from the ISA speed of sound at the current altitude.

## Syntax

- ASCII, LF line endings, a newline after the last line.
- Fields are separated by exactly one space; no leading or trailing spaces, no
  blank lines, no comment lines.
- Every line and every column appears exactly once, in the order given below.
- Real numbers match `[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?`, are finite and use a
  decimal point (never a comma). They are written as the shortest decimal that
  converts back to the same IEEE 754 double, so `strtod` in the `C` locale
  recovers every value exactly.
- Integers (`version`, `<rows>`) are unsigned decimal.
- `name` has at most 63 characters and every table 2 to 256 rows.

```
acs5_aero <version>
name <str>
ref_diameter_m <real>
ref_area_m2 <real>
length_m <real>
rail_length_m <real>
site_altitude_m <real>
canard_max_deflection_deg <real>
canard_stall_deg <real>
canard_x_cp_m <real>
canard_mac_radius_m <real>
table aero <rows>
mach nose_cna nose_x_cp_m tail_cna tail_x_cp_m canard_fin_cna tail_clp canard_clp canard_roll_forcing tail_roll_forcing cd_off cd_on
<rows lines of 12 reals>
end
table mass <rows>
t_s thrust_n mass_kg x_cg_m ixx_kgm2 iyy_kgm2
<rows lines of 6 reals>
end
```

A reader also rejects a file in which a table has fewer than 2 rows or its first
column (`mach`, `t_s`) does not start at 0 and increase strictly.

`version` is 3. Any change to the keys, columns, their order or their meaning
increments it; a reader rejects a version it does not know.

## Scalars

| Key | Unit | Meaning |
|---|---|---|
| `name` | — | rocket name, printable ASCII (0x21–0x7E), no spaces |
| `ref_diameter_m` | m | reference diameter d: body tube outer diameter |
| `ref_area_m2` | m² | reference area S = π d² / 4 |
| `length_m` | m | nose tip to the aft end of the body tube |
| `rail_length_m` | m | launch rail length |
| `site_altitude_m` | m | launch site altitude above sea level (ISA) |
| `canard_max_deflection_deg` | deg | deflection limit of each canard |
| `canard_stall_deg` | deg | local angle of a canard at which its lift stops growing |
| `canard_x_cp_m` | m | axial centre of pressure of one canard |
| `canard_mac_radius_m` | m | distance from the rocket axis to the spanwise area centroid of one canard |

## Table `aero`

Mach 0 upwards; `acs5-aero` writes Mach 0 to 0.8 in steps of 0.05 (each value the double
nearest to k·0.05). The rocket always has four canards in X layout, 90° apart.

| Column | Unit | Meaning |
|---|---|---|
| `mach` | — | Mach number |
| `nose_cna` | 1/rad | normal-force slope of the nose (Barrowman 1967) |
| `nose_x_cp_m` | m | centre of pressure of the nose |
| `tail_cna` | 1/rad | normal-force slope of the whole tail fin set, body interference K_T(B) included; fin–fin interference for more than four fins (Niskanen 2009). Independent of roll angle. |
| `tail_x_cp_m` | m | centre of pressure of the tail fins |
| `canard_fin_cna` | 1/rad | normal-force slope of one canard, body interference K_T(B) = 1 + r/(s + r) included; the force is normal to that canard's plane |
| `tail_clp` | — | roll damping of the whole tail set, negative |
| `canard_clp` | — | roll damping of the whole canard set (undeflected), negative |
| `canard_roll_forcing` | 1/rad | roll moment of one canard per radian of its local angle α_i |
| `tail_roll_forcing` | 1/rad | roll moment of the whole tail set per radian of a cant common to every tail fin |
| `cd_off` | — | zero-lift drag coefficient, motor not burning |
| `cd_on` | — | zero-lift drag coefficient, motor burning (base area reduced by the motor cross-section) |

### Local flow

The velocity of the air relative to a point at axial position x is
v = −(v_cg + ω × r), with v_cg the body velocity at the CG relative to the
air, ω the body angular rate and r = (x_cg − x)·z_b the vector from the CG to
the point. Its component perpendicular to z_b is the crossflow w; its
component along −z_b is the axial flow. A component at x therefore sees the
pitch and yaw rates through ω × r; this is the only pitch and yaw damping of the
model, and the file has no separate damping coefficient (Barrowman 1967).
The airspeed V, the Mach number and q̄ = ½ρV² in every formula below are
evaluated at the CG (V = |v_cg|).

### Normal force

Nose and tail set each act at their `*_x_cp_m`, with the local flow evaluated
there:

    N = q̄·S·CNα·α,   α = atan2(|w|, axial flow),   force along w

The body tube carries no lift term. A tail fin cant changes only the roll moment (below).

Each canard i acts at `canard_x_cp_m`, `canard_mac_radius_m` from the axis.
Its deflection δ_i is positive when it produces a positive roll moment. n_i is
the unit normal to canard i's plane, perpendicular to z_b, oriented so that
positive δ_i produces force along +n_i. The flow term is the crossflow at
`canard_x_cp_m` along n_i, evaluated without the roll rate (ω with its z_b
component removed):

    α_i = (w·n_i) / V + δ_i,   |α_i| limited to canard_stall_deg
    N_i = q̄·S·canard_fin_cna·α_i,   force along n_i

δ_i is limited to `canard_max_deflection_deg`. The canards sit at 90° spacing
in an X layout; their indexing, roll positions and the δ_i ↔ servo channel
mapping belong to the simulator configuration. With all δ_i = 0 the four
canards together give 2·`canard_fin_cna`, Barrowman's N/2 rule.

### Roll

Roll moment of canard i, from its normal force at `canard_mac_radius_m`:

    L_i = N_i·canard_mac_radius_m = q̄·S·d·canard_roll_forcing·α_i

`canard_roll_forcing` = `canard_fin_cna`·`canard_mac_radius_m`/`ref_diameter_m`.
A cant ε common to every tail fin, positive in the sense of a positive canard δ, gives

    L_tail_cant = q̄·S·d·tail_roll_forcing·ε

`tail_roll_forcing` = n·CNα₁·r_mac/d over the n tail fins, with CNα₁ the slope of one tail fin and r_mac its spanwise area centroid radius, as for the canards.

Roll damping of each fin set comes only from its C_lp column (`tail_clp`,
`canard_clp`):

    L = q̄·S·d·C_lp·(p·d / V) = ½ρV·S·d²·C_lp·p

The tail roll moment induced by the canard wake is not in the file. The
simulator applies L_tail = k_int·ΣL_i, with k_int a Monte Carlo parameter in
[−0.5, +1]; a negative k_int is a tail counter-torque that cancels part of the
canard roll moment. See "Canard–tail interaction" in `docs/design.md`.

### Drag

Axial drag D = q̄·S·C_D acts along −z_b, with C_D = `cd_on` while the motor
burns (t below the last `t_s` of the mass table) and `cd_off` otherwise.
Both are zero-lift drag only: no induced drag and no canard deflection drag. They are computed at `site_altitude_m` (ISA), which
sets the Reynolds number at every Mach; below Mach 0.05 the Reynolds number is
held at its Mach 0.05 value.

## Table `mass`

Rows at the RASP thrust-curve points and every 0.05 s (each the double nearest
to k·0.05), merged and strictly increasing; the first row is t = 0 (ignition),
the last is the burn time. Interpolate linearly; after the last row thrust is
zero and the mass properties are those of the last row.

| Column | Unit | Meaning |
|---|---|---|
| `t_s` | s | time since ignition |
| `thrust_n` | N | thrust along the body axis |
| `mass_kg` | kg | total mass, motor included |
| `x_cg_m` | m | centre of gravity |
| `ixx_kgm2` | kg·m² | roll moment of inertia about the body axis |
| `iyy_kgm2` | kg·m² | pitch moment of inertia about a transverse axis through the CG; yaw is equal |
