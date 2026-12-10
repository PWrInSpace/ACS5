# Rocket file (TOML)

Input of `acs5-aero` (`tools/aero`). The reference airframe is
`tools/aero/rockets/nominal.toml`.

## Conventions

- SI units, named by the key suffix: `_m`, `_kg`, `_kgm3` (kg/m³), `_pa`, `_deg`.
- Every axial position (`x_*`) is measured from the nose tip, positive aft.
- Every key listed below is required unless marked optional. An unknown or
  misspelt key is an error.
- Ranges are plausibility limits that catch unit mistakes (mm for m, g for kg);
  they do not bound the design. `(a, b]` excludes a, `[a, b]` includes it.

## Top level

| Key | Range | Meaning |
|---|---|---|
| `name` | printable ASCII, no spaces | rocket name, copied to the `.aero` file |

## `[nose]`

| Key | Range | Meaning |
|---|---|---|
| `shape` | `cone`, `ogive`, `vonkarman` | nose profile; `ogive` is tangent |
| `length_m` | (0, 10] | nose length; the body tube starts here |
| `wall_thickness_m` | (0, 0.05] | shell thickness |
| `density_kgm3` | (0, 20000] | shell material density |

## `[body]`

| Key | Range | Meaning |
|---|---|---|
| `diameter_m` | [0.02, 0.5] | outer diameter; the reference diameter d |
| `length_m` | (0, 10] | tube length; the rocket ends at `nose.length_m + body.length_m` |
| `wall_thickness_m` | (0, 0.05] | tube wall thickness |
| `density_kgm3` | (0, 20000] | tube material density |
| `roughness_m` | [0, 0.001] | surface roughness height, for skin friction |

## `[tail]` and `[canards]`

Each is one set of equally spaced trapezoidal fins.

| Key | Range | Meaning |
|---|---|---|
| `count` | tail 3–8; canards exactly 4 (X layout) | number of fins |
| `root_chord_m` | (0, 1] | chord at the body |
| `tip_chord_m` | [0, 1] | chord at the tip |
| `span_m` | (0, 1] | height from the body surface to the tip |
| `sweep_m` | [0, 1] | axial distance from the root leading edge to the tip leading edge |
| `thickness_m` | (0, 0.05] | fin thickness |
| `x_root_le_m` | [0, 10] | root leading edge |
| `density_kgm3` | (0, 20000] | fin material density |
| `leading_edge` | `rounded`, `square` | leading-edge profile, for pressure drag |

`[canards]` also has:

| Key | Range | Meaning |
|---|---|---|
| `max_deflection_deg` | (0, 30] | servo deflection limit |
| `stall_deg` | (0, 45] | local angle at which canard lift stops growing |

Both fin sets must lie on the body tube, and the canards must be ahead of the tail.

## `[motor]`

| Key | Range | Meaning |
|---|---|---|
| `file` | — | RASP `.eng` file, relative to this TOML file |
| `x_aft_m` | (0, 10] | aft end of the motor |

The motor must fit inside the body tube.

## `[[mass]]`

Zero or more components not covered by nose, body and fins (avionics, servos,
recovery, ballast).

| Key | Range | Meaning |
|---|---|---|
| `name` | — | label |
| `mass_kg` | [0, 100] | mass |
| `x_m` | [0, 10], inside the rocket | centre of the component |
| `shape` | `point`, `cylinder`, `box` | inertia model |

The shape decides which dimensions are required; any other dimension is an error.

| `shape` | Dimensions, each (0, 10] |
|---|---|
| `point` | none |
| `cylinder` | `radius_m`, `length_m` (solid, along the rocket axis) |
| `box` | `length_m` (along the axis), `width_m`, `height_m` |

## `[mass_override]` (optional)

Replaces the computed dry mass and CG with measured values once the airframe is
weighed; the computed inertia is scaled by the mass ratio.

| Key | Range | Meaning |
|---|---|---|
| `dry_mass_kg` | (0, 200] | rocket mass without the motor |
| `dry_x_cg_m` | [0, 10], inside the rocket | CG without the motor |

## `[launch]`

| Key | Range | Meaning |
|---|---|---|
| `rail_length_m` | (0, 50] | launch rail length |
| `site_altitude_m` | [−500, 6000] | launch site altitude above sea level (ISA) |

## `[mission]`

| Key | Range | Meaning |
|---|---|---|
| `qbar_floor_pa` | (0, 100000] | dynamic pressure below which the canards no longer have authority; ends the coast and canard-authority windows |
