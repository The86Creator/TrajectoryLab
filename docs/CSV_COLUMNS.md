# CSV Output Column Reference

Authoritative specification for simulation logs written by `data/logger.py`.

**Format:** comma-separated values, UTF-8, header row + one data row per logged timestep.  
**Source of truth in code:** `data/logger.py` → `COLUMNS`

---

## Overview

| Property | Value |
|----------|--------|
| Default path | `output/suborbital_hop.csv` (configurable in mission YAML) |
| Log rate | Every `simulation.log_every` integration steps |
| Primary Godot frame | **ECEF** position/velocity |
| Internal dynamics frame | **ECI** (also logged) |
| Attitude quaternion | Body → **ECI**, scalar-first `(w, x, y, z)` |

**Not logged in v1** (listed in ARCHITECTURE.md but deferred):

- ECEF quaternion (`quat_ecef_*`)
- Local NED position/velocity (`pos_ned_*`, `vel_ned_*`)
- NED Euler angles (`euler_ned_*`)

---

## Column Index

| # | Column | Type | Unit | Description |
|---|--------|------|------|-------------|
| 1 | `time_s` | float | s | Simulation time since liftoff |
| 2 | `pos_ecef_x` | float | m | Position X in Earth-Centered Earth-Fixed frame |
| 3 | `pos_ecef_y` | float | m | Position Y in ECEF |
| 4 | `pos_ecef_z` | float | m | Position Z in ECEF |
| 5 | `vel_ecef_x` | float | m/s | Velocity X in ECEF (Earth-relative, includes frame rotation) |
| 6 | `vel_ecef_y` | float | m/s | Velocity Y in ECEF |
| 7 | `vel_ecef_z` | float | m/s | Velocity Z in ECEF |
| 8 | `pos_eci_x` | float | m | Position X in Earth-Centered Inertial frame |
| 9 | `pos_eci_y` | float | m | Position Y in ECI |
| 10 | `pos_eci_z` | float | m | Position Z in ECI |
| 11 | `vel_eci_x` | float | m/s | Velocity X in ECI (inertial) |
| 12 | `vel_eci_y` | float | m/s | Velocity Y in ECI |
| 13 | `vel_eci_z` | float | m/s | Velocity Z in ECI |
| 14 | `quat_w` | float | — | Body→ECI quaternion scalar component |
| 15 | `quat_x` | float | — | Body→ECI quaternion X |
| 16 | `quat_y` | float | — | Body→ECI quaternion Y |
| 17 | `quat_z` | float | — | Body→ECI quaternion Z |
| 18 | `euler_roll` | float | rad | Roll from ZYX Euler (body→ECI DCM) |
| 19 | `euler_pitch` | float | rad | Pitch from ZYX Euler |
| 20 | `euler_yaw` | float | rad | Yaw from ZYX Euler |
| 21 | `omega_x` | float | rad/s | Body angular rate about body +x |
| 22 | `omega_y` | float | rad/s | Body angular rate about body +y |
| 23 | `omega_z` | float | rad/s | Body angular rate about body +z |
| 24 | `altitude_m` | float | m | Geodetic altitude above WGS-84 ellipsoid |
| 25 | `lat_deg` | float | ° | Geodetic latitude |
| 26 | `lon_deg` | float | ° | Geodetic longitude |
| 27 | `ground_range_m` | float | m | Cumulative great-circle distance from launch site along surface |
| 28 | `mach` | float | — | Mach number from air-relative speed |
| 29 | `q_bar_pa` | float | Pa | Dynamic pressure (½ρV²) |
| 30 | `alpha_deg` | float | ° | Angle of attack (aero model) |
| 31 | `beta_deg` | float | ° | Sideslip angle (aero model) |
| 32 | `mass_kg` | float | kg | Total vehicle mass |
| 33 | `thrust_n` | float | N | Thrust magnitude along engine axis |
| 34 | `thrust_mdot_kg_s` | float | kg/s | Propellant mass flow rate |
| 35 | `fin_pitch_deg` | float | ° | Commanded fin pitch deflection |
| 36 | `fin_yaw_deg` | float | ° | Commanded fin yaw deflection |
| 37 | `gimbal_pitch_deg` | float | ° | Commanded engine gimbal pitch |
| 38 | `gimbal_yaw_deg` | float | ° | Commanded engine gimbal yaw |
| 39 | `guidance_phase` | string | — | Active guidance phase name (see below) |
| 40 | `cmd_pitch_deg` | float | ° | Guidance pitch command from horizon (90° = vertical) |
| 41 | `cmd_yaw_deg` | float | ° | Guidance yaw/azimuth command |
| 42 | `cmd_roll_deg` | float | ° | Guidance roll command |
| 43 | `accel_body_x` | float | m/s² | Total specific acceleration in body +x |
| 44 | `accel_body_y` | float | m/s² | Total specific acceleration in body +y |
| 45 | `accel_body_z` | float | m/s² | Total specific acceleration in body +z |
| 46 | `drag_n` | float | N | Aerodynamic drag force magnitude |
| 47 | `lift_n` | float | N | Aerodynamic lift force magnitude |
| 48 | `side_force_n` | float | N | Aerodynamic side force magnitude |
| 49 | `sma_m` | float | m | Osculating semi-major axis (negative = hyperbolic) |
| 50 | `ecc` | float | — | Osculating eccentricity |
| 51 | `inc_deg` | float | ° | Osculating inclination |
| 52 | `raan_deg` | float | ° | Osculating right ascension of ascending node |
| 53 | `argp_deg` | float | ° | Osculating argument of perigee |
| 54 | `nu_deg` | float | ° | Osculating true anomaly |
| 55 | `apogee_m` | float | m | Apogee radius from osculating elements (NaN if e ≥ 1) |
| 56 | `perigee_m` | float | m | Perigee radius from osculating elements |
| 57 | `specific_energy_j_kg` | float | J/kg | Specific orbital energy (½v² − μ/r) |

**Total columns:** 57

---

## Column Groups (Detail)

### Time

| Column | Unit | Notes |
|--------|------|-------|
| `time_s` | s | `t = 0` at liftoff; not wall-clock time |

### ECEF kinematics

Earth-Centered Earth-Fixed (WGS-84). At `t = 0`, ECEF coincides with ECI by convention.

| Column | Unit | Frame | Notes |
|--------|------|-------|-------|
| `pos_ecef_x/y/z` | m | ECEF | Cartesian position |
| `vel_ecef_x/y/z` | m/s | ECEF | Velocity relative to rotating Earth |

**Godot playback:** use `pos_ecef_*` for Earth-fixed scene placement.

### ECI kinematics

Earth-Centered Inertial — same integration frame as the simulator.

| Column | Unit | Frame | Notes |
|--------|------|-------|-------|
| `pos_eci_x/y/z` | m | ECI | Cartesian position |
| `vel_eci_x/y/z` | m/s | ECI | Inertial velocity |

### Attitude

| Column | Unit | Frame | Notes |
|--------|------|-------|-------|
| `quat_w`, `quat_x`, `quat_y`, `quat_z` | — | body→ECI | Unit quaternion; scalar-first |
| `euler_roll`, `euler_pitch`, `euler_yaw` | rad | body→ECI | ZYX extraction from DCM |

**Body axes:** +z = nose/thrust, +x = right, +y = down (right-handed).

### Angular rates

| Column | Unit | Frame | Notes |
|--------|------|-------|-------|
| `omega_x`, `omega_y`, `omega_z` | rad/s | body | Rigid-body angular velocity |

### Local environment

| Column | Unit | Notes |
|--------|------|-------|
| `altitude_m` | m | Height above WGS-84 ellipsoid |
| `lat_deg` | ° | Geodetic latitude |
| `lon_deg` | ° | Geodetic longitude |
| `ground_range_m` | m | Cumulative great-circle path length from launch site |
| `mach` | — | \|V_air\| / speed of sound |
| `q_bar_pa` | Pa | Dynamic pressure |
| `alpha_deg` | ° | Angle of attack |
| `beta_deg` | ° | Sideslip angle |

### Mass and propulsion

| Column | Unit | Notes |
|--------|------|-------|
| `mass_kg` | kg | Dry + remaining propellant |
| `thrust_n` | N | 0 during coast |
| `thrust_mdot_kg_s` | kg/s | Mass flow; 0 when not burning |

### Control actuators

| Column | Unit | Notes |
|--------|------|-------|
| `fin_pitch_deg` | ° | Fin pitch command (autopilot) |
| `fin_yaw_deg` | ° | Fin yaw command |
| `gimbal_pitch_deg` | ° | Engine gimbal pitch |
| `gimbal_yaw_deg` | ° | Engine gimbal yaw |

### Guidance

| Column | Type | Notes |
|--------|------|-------|
| `guidance_phase` | string | See phase values below |
| `cmd_pitch_deg` | ° | From local horizon |
| `cmd_yaw_deg` | ° | Azimuth / heading |
| `cmd_roll_deg` | ° | Roll target |

**`guidance_phase` values (suborbital hop):**

| Value | Meaning |
|-------|---------|
| `vertical` | Hold vertical ascent |
| `roll` | Roll program |
| `kickover` | Pitch kickover maneuver |
| `gravity_turn` | Velocity-aligned ascent (powered) |
| `coast` | Post-burnout ballistic flight |

### Accelerations and aero forces

| Column | Unit | Notes |
|--------|------|-------|
| `accel_body_x/y/z` | m/s² | Total specific force in body frame (includes gravity projected into body) |
| `drag_n` | N | Scalar drag magnitude |
| `lift_n` | N | Scalar lift magnitude |
| `side_force_n` | N | Scalar side-force magnitude |

### Osculating orbital elements

Computed from ECI `pos` and `vel` each logged step as an instantaneous two-body fit. **Not** a true Keplerian orbit under drag/thrust.

| Column | Unit | Notes |
|--------|------|-------|
| `sma_m` | m | Semi-major axis; **negative** for hyperbolic arcs |
| `ecc` | — | Eccentricity; > 1 hyperbolic, < 1 elliptical |
| `inc_deg` | ° | Inclination |
| `raan_deg` | ° | Right ascension of ascending node |
| `argp_deg` | ° | Argument of perigee |
| `nu_deg` | ° | True anomaly |
| `apogee_m` | m | Radius at apogee; NaN when undefined |
| `perigee_m` | m | Radius at perigee |
| `specific_energy_j_kg` | J/kg | Negative = bound; positive = hyperbolic |

**Suborbital hop:** use `apogee_m` and `altitude_m` as quick sanity checks; expect hyperbolic or high-eccentricity values during coast.

---

## Frame and Epoch Conventions

```
t = 0:     ECI ≡ ECEF (Greenwich on +X)
Earth spin: Ω about Z for ECEF transforms
Quaternion: body → ECI (v_eci = R(q) @ v_body)
ECEF vel:   inertial velocity mapped to Earth-fixed (subtracts ω×r effect)
```

---

## Godot Importer Hints

Minimum columns for Earth-fixed playback:

| Purpose | Columns |
|---------|---------|
| Time | `time_s` |
| Position | `pos_ecef_x`, `pos_ecef_y`, `pos_ecef_z` |
| Attitude | `quat_w`, `quat_x`, `quat_y`, `quat_z` (body→ECI; transform to ECEF in engine if needed) |

Optional HUD / debug:

| Purpose | Columns |
|---------|---------|
| Altitude | `altitude_m` |
| Speed | derive from `vel_ecef_*` or use `mach` |
| Phase | `guidance_phase` |
| Apogee check | `apogee_m`, `altitude_m` |

---

## Extending the Schema

To add columns:

1. Append name to `COLUMNS` in `data/logger.py`
2. Populate the field in `Logger.log_state()` (or `log()`)
3. Update this document

The writer always emits every column in `COLUMNS`; missing values are written as empty strings.

---

## Related Docs

- [USER_GUIDE.md](USER_GUIDE.md) — how to run sims and plot CSVs  
- [BACKEND.md](BACKEND.md) — how values are computed  
- [ARCHITECTURE.md](../ARCHITECTURE.md) — design rationale and future columns  
