# 6DOF Rocket Simulator - Architecture

**Project Goal**  
Build a clean, modular 6DOF rocket simulator for orbital and suborbital trajectories. The design emphasizes separation between reusable core physics/control and swappable vehicle/guidance models, with clean data output for Godot visualization.

## Design Philosophy

- **Core** = reusable engine (dynamics, integration, environment, navigation + low-level control).
- **Models** = all specific numbers and pluggable strategies.
- Interfaces live in Core so the engine remains stable.
- Guidance strategies are swappable and live in the Model layer.
- Poliastro will be used inside specific guidance modules.

## Layered Architecture

### Core Layer (Engine)
Low-level calculations and infrastructure.

| Module                    | Responsibility                                      | Key Contents |
|---------------------------|-----------------------------------------------------|--------------|
| `core/dynamics.py`        | 6DOF rigid-body equations                           | Forces, moments, translational + rotational dynamics |
| `core/state.py`           | State vector definition                             | `State` dataclass and quaternion helpers |
| `core/integrator.py`      | Numerical integration                               | RK4 integrator |
| `core/environment.py`     | Environmental models                                | Earth gravity (point-mass + J2), atmosphere model |
| `core/navigation.py`      | Navigation + Low-level Control + Guidance Interface | - Basic state handling<br>- Autopilot (PID moment controller, rate loops)<br>- `GuidanceInterface` definition |

### Model Layer (Configurable)
Vehicle-specific data and guidance strategies.

| Module                  | Responsibility                                      | Notes |
|-------------------------|-----------------------------------------------------|-------|
| `models/vehicle.py`     | Vehicle definition and parameters                   | Mass properties, inertia, aero data, propulsion |
| `models/guidance/`      | Concrete guidance strategy implementations          | One strategy per file. Some strategies may internally use poliastro (e.g. Lambert targeting). All follow the interface from `core/navigation.py` |

### Supporting Components

- `core/simulator.py` — Main simulation loop that connects Vehicle + Guidance + Core systems.
- `data/logger.py` — Standardized CSV output designed for the Godot visualizer.
- `tests/` — Unit and validation tests.

## Data Flow

```
┌─────────────┐     ┌──────────────────┐     ┌─────────────────┐
│   Vehicle   │────▶│    Simulator     │◀────│    Guidance     │
│   (Model)   │     │     (Core)       │     │    (Model)      │
└─────────────┘     └────────┬─────────┘     └─────────────────┘
                             │
              ┌──────────────┼──────────────┐
              ▼              ▼              ▼
        ┌──────────┐  ┌────────────┐  ┌─────────────┐
        │ Dynamics │  │Environment │  │ Navigation  │
        │  (Core)  │  │   (Core)   │  │   (Core)    │
        └────┬─────┘  └─────┬──────┘  └──────┬──────┘
             │              │                │
             └──────────────┼────────────────┘
                            ▼
                     ┌─────────────┐
                     │ Integrator  │
                     │   (Core)    │
                     └──────┬──────┘
                            ▼
                     ┌─────────────┐
                     │   Logger    │
                     │   (Data)    │
                     └──────┬──────┘
                            ▼
                     ┌─────────────┐
                     │   Godot     │
                     │ Visualizer  │
                     └─────────────┘
```

**Per-timestep loop:**

1. **Guidance** reads current `State` and mission context, outputs attitude/thrust commands via `GuidanceInterface`.
2. **Navigation** applies low-level autopilot (rate loops, PID moment control) to convert commands into fin/thrust-vector actuation.
3. **Vehicle** supplies mass properties, inertia, aero coefficients, and propulsion thrust curves for the current flight phase.
4. **Environment** provides gravity (point-mass + J2), atmospheric density/pressure, and wind if modeled.
5. **Dynamics** assembles forces and moments (aero, thrust, gravity), computes translational and rotational accelerations.
6. **Integrator** advances the `State` vector (position, velocity, quaternion, angular rates) via RK4.
7. **Logger** records standardized CSV rows (time, position, attitude, velocities, control surfaces, thrust, etc.) for Godot playback.

## Implementation Plan

This plan sequences work so each phase produces testable, runnable milestones before layering complexity.

### Phase 0 — Project Scaffolding
- [x] Initialize Python package layout: `core/`, `models/`, `models/guidance/`, `data/`, `tests/`
- [x] Add `pyproject.toml` with dependencies: `numpy`, `scipy`, `poliastro` (guidance only), `pytest`
- [x] Add `.gitignore` for Python artifacts, virtual environments, and CSV output
- [x] Define coding conventions: type hints, SI units, ECEF or ECI frame documented in `core/state.py`

### Phase 1 — State & Integration Foundation
- [x] Implement `core/state.py`: `State` dataclass (position, velocity, quaternion, angular velocity), quaternion normalization and rotation helpers
- [x] Implement `core/integrator.py`: fixed-timestep RK4 with derivative callback interface
- [x] Unit tests: quaternion math, energy conservation on free-fall (no drag)

### Phase 2 — Environment Models
- [x] Implement `core/environment.py`: WGS-84 constants, point-mass gravity, optional J2 perturbation
- [x] Add simple atmosphere model (e.g. exponential or US Standard Atmosphere table)
- [x] Validation tests: compare gravity magnitude vs. altitude; J2 effect direction sanity check

### Phase 3 — Dynamics Engine
- [x] Implement `core/dynamics.py`: rigid-body EOMs, force/moment accumulation interface
- [x] Support aerodynamic forces from vehicle-supplied coefficients (alpha, beta, Mach)
- [x] Support thrust and gimbal moments from vehicle propulsion model
- [x] Integration test: ballistic arc with known analytical approximations

### Phase 4 — Vehicle Model
- [x] Implement `models/vehicle.py`: mass properties (including propellant burn), inertia tensor, aero model, engine thrust curve
- [x] Define a reference vehicle config in `configs/suborbital_hop.yaml`
- [x] Tests: mass decreases with burn; thrust aligns with body axis

### Phase 5 — Navigation & Control
- [x] Implement `core/navigation.py`: `GuidanceInterface` abstract base class
- [x] Implement autopilot: attitude rate loops, PID moment controller, actuator limits
- [x] Add a simple guidance stub (`models/guidance/gravity_turn.py` or `hold_attitude.py`) for closed-loop testing
- [x] Tests: step response of autopilot; interface contract for guidance strategies

### Phase 6 — Simulator Loop
- [x] Implement `core/simulator.py`: wire Vehicle + Guidance + Dynamics + Environment + Integrator
- [x] Configurable timestep, duration, and initial conditions
- [x] End-to-end test: short suborbital hop with logging enabled

### Phase 7 — Data Logger & Godot Output
- [x] Implement `data/logger.py`: CSV schema per **Logger Output** section below
- [x] Document CSV column spec for Godot importer — see [docs/CSV_COLUMNS.md](docs/CSV_COLUMNS.md)
- [x] Smoke test: run simulation, verify CSV parses and columns are consistent

### Phase 8 — Advanced Guidance (Poliastro)
- [ ] Implement Lambert targeting guidance in `models/guidance/lambert_target.py` using poliastro internally
- [ ] Keep poliastro confined to guidance modules — Core remains dependency-free of orbital libraries
- [ ] Validation: compare Lambert transfer against known two-body solution

### Phase 9 — Test Suite & CI
- [ ] Expand `tests/` with regression cases (known trajectory snapshots)
- [ ] Add GitHub Actions workflow: lint + pytest on push
- [x] README with quickstart, architecture link, and example run command

### Suggested Directory Tree (Target)

```
TrajectoryLab/
├── ARCHITECTURE.md
├── DEMO_SUBORBITAL_HOP.md
├── configs/
│   └── suborbital_hop.yaml
├── pyproject.toml
├── README.md
├── analysis/
│   ├── __init__.py
│   └── plotter.py
├── docs/
│   ├── README.md
│   ├── USER_GUIDE.md
│   ├── BACKEND.md
│   └── CSV_COLUMNS.md
├── core/
│   ├── __init__.py
│   ├── state.py
│   ├── integrator.py
│   ├── environment.py
│   ├── dynamics.py
│   ├── navigation.py
│   └── simulator.py
├── models/
│   ├── __init__.py
│   ├── vehicle.py
│   ├── aero/
│   │   └── analytical_coeffs.py
│   ├── propulsion/
│   │   └── solid_motor.py
│   └── guidance/
│       ├── __init__.py
│       ├── hold_attitude.py
│       ├── gravity_turn.py
│       ├── pitch_kickover.py
│       ├── roll_program.py
│       ├── suborbital_hop.py
│       └── lambert_target.py
├── data/
│   ├── __init__.py
│   └── logger.py
├── output/
└── tests/
    ├── test_state.py
    ├── test_integrator.py
    ├── test_environment.py
    ├── test_dynamics.py
    ├── test_navigation.py
    └── test_simulator.py
```

### Key Design Decisions (Locked In)

| Decision | Choice | Rationale |
|----------|--------|-----------|
| Integration method | RK4, fixed timestep | Predictable, sufficient for 6DOF; easy to debug |
| Internal dynamics frame | ECI | Natural for J2, orbital guidance, and poliastro |
| Godot export frame | **ECEF primary** (+ ECI logged) | ECEF maps directly to Earth-fixed Godot scenes; ECI kept for analysis |
| Vehicle config format | **YAML** | Single config file per run: vehicle + mission + simulation |
| Complex subsystems | Python code + YAML refs | Aero/propulsion models that don't fit YAML stay in `models/`; YAML points to them |
| Aero model (v1) | **Analytical coefficients** | No lookup-table data generation required; upgrade path to tables later |
| First demo mission | **Suborbital hop** | See [DEMO_SUBORBITAL_HOP.md](DEMO_SUBORBITAL_HOP.md) |
| Guidance coupling | Interface in Core, implementations in Models | Stable engine, swappable strategies |
| Poliastro scope | Guidance modules only | Avoids leaking orbital deps into physics core |
| Output format | CSV, one column per variable | Simple, Godot-friendly, human-inspectable |

### Resolved Design Questions

#### 1. Reference Frames & Logger Output

Simulation runs internally in **ECI**. The logger exports **both ECEF and ECI** for every timestep, plus local NED equivalents where useful. Godot uses ECEF as the primary playback frame.

**Coordinate frames logged (each gets its own columns):**

| Frame | Position | Velocity | Attitude |
|-------|----------|----------|----------|
| ECEF | `pos_ecef_x/y/z` | `vel_ecef_x/y/z` | `quat_ecef_w/x/y/z` |
| ECI | `pos_eci_x/y/z` | `vel_eci_x/y/z` | `quat_eci_w/x/y/z` |
| Local NED | `pos_ned_n/e/d` | `vel_ned_n/e/d` | `euler_ned_roll/pitch/yaw` |

**Implemented CSV column list (v1):** see [docs/CSV_COLUMNS.md](docs/CSV_COLUMNS.md) for the full per-column reference. Summary:

| Group | Columns |
|-------|---------|
| Time | `time_s` |
| ECEF kinematics | `pos_ecef_x`, `pos_ecef_y`, `pos_ecef_z`, `vel_ecef_x`, `vel_ecef_y`, `vel_ecef_z` |
| ECI kinematics | `pos_eci_x`, `pos_eci_y`, `pos_eci_z`, `vel_eci_x`, `vel_eci_y`, `vel_eci_z` |
| Attitude | `quat_w`, `quat_x`, `quat_y`, `quat_z` (body→ECI), `euler_roll`, `euler_pitch`, `euler_yaw` |
| Angular rates | `omega_x`, `omega_y`, `omega_z` (body frame, rad/s) |
| Local environment | `altitude_m`, `lat_deg`, `lon_deg`, `ground_range_m`, `mach`, `q_bar_pa`, `alpha_deg`, `beta_deg` |
| Mass & propulsion | `mass_kg`, `thrust_n`, `thrust_mdot_kg_s` |
| Control | `fin_pitch_deg`, `fin_yaw_deg`, `gimbal_pitch_deg`, `gimbal_yaw_deg` |
| Guidance | `guidance_phase`, `cmd_pitch_deg`, `cmd_yaw_deg`, `cmd_roll_deg` |
| Accelerations | `accel_body_x`, `accel_body_y`, `accel_body_z` |
| Aero forces | `drag_n`, `lift_n`, `side_force_n` |
| Orbital elements (osculating) | `sma_m`, `ecc`, `inc_deg`, `raan_deg`, `argp_deg`, `nu_deg`, `apogee_m`, `perigee_m`, `specific_energy_j_kg` |

Columns are extensible — the logger writes a header row and any module can register additional fields.

**Orbital elements** are computed each timestep from ECI `pos`/`vel` as **osculating** (instantaneous two-body) values. Always log them — cheap to compute and useful across the full project:

| Element | Column | Notes |
|---------|--------|-------|
| Semi-major axis | `sma_m` | Negative for hyperbolic (suborbital hop); positive for closed orbit |
| Eccentricity | `ecc` | > 1 hyperbolic, ≈ 1 parabolic, < 1 elliptical |
| Inclination | `inc_deg` | Always meaningful |
| RAAN | `raan_deg` | Always meaningful (above equator) |
| Argument of perigee | `argp_deg` | Meaningful when `ecc` is not near 0 or 1 |
| True anomaly | `nu_deg` | Position on the osculating conic |
| Apogee / perigee radius | `apogee_m`, `perigee_m` | Derived; apogee altitude is a handy suborbital hop metric |
| Specific orbital energy | `specific_energy_j_kg` | Negative = bound orbit; zero = escape; positive = hyperbolic |

For the suborbital hop demo, treat these as diagnostic (expected apogee, eccentricity > 1 during coast) rather than guidance inputs. They become primary telemetry once orbital missions are added.

#### 2. Vehicle Config — YAML + Code

YAML holds clean numeric inputs and references:

```yaml
# configs/suborbital_hop.yaml (sketch)
vehicle:
  name: sounding_rocket_v1
  dry_mass_kg: 75.0
  propellant_mass_kg: 150.0
  inertia_dry: [12.0, 12.0, 0.5]       # Ixx, Iyy, Izz
  body_diameter_m: 0.30
  body_length_m: 5.0
  cg_offset_m: 2.5                      # from nose tip

propulsion:
  model: models.propulsion.solid_motor  # Python class reference
  thrust_curve: configs/thrust_curve.csv
  burn_time_s: 75.0

aero:
  model: models.aero.analytical_coeffs  # Python class reference
  Cd0: 0.35
  Cd_alpha: 0.05                        # per rad²
  Cl_alpha: 2.5                         # per rad
  Cm_alpha: -0.8                        # per rad (static stability)
  ref_area_m2: 0.0707                     # pi * r²
  ref_length_m: 5.0
```

Complex models (thrust curves with temperature correction, fin deflection aero, staging logic) live in Python under `models/` and are referenced by name from YAML.

#### 3. Aero Model — Recommendation

**Start with analytical coefficients, not lookup tables.**

| Approach | Pros | Cons |
|----------|------|------|
| **Analytical (v1)** | No aero expertise needed; coefficients are intuitive; fast to tune | Less accurate at high Mach/transonic |
| Lookup tables (v2) | Accurate across flight envelope | Requires DATCOM, CFD, or wind-tunnel data |

**v1 model:** `F_aero = q_bar * S_ref * [Cd(Mach,α), Cl(Mach,α), Cm(Mach,α)]` where:

- `Cd = Cd0 + Cd_alpha * alpha²`
- `Cl = Cl_alpha * alpha`
- `Cm = Cm_alpha * alpha + Cm_q * q_hat` (optional damping)

Coefficients come from textbook values or rough Barrowman estimates based on body geometry in YAML (diameter, fin span, nose type). Good enough for a suborbital hop demo.

**Upgrade path to lookup tables:**

1. Keep the same `AeroModel` interface in `models/vehicle.py`.
2. Add `models/aero/lookup_table.py` that reads a CSV grid (`Mach × alpha → Cd, Cl, Cm`).
3. Generate table data later via Missile DATCOM, OpenRocket export, or CFD — no rush for v1.

#### 4. First Demo Mission

**Suborbital hop** — see [DEMO_SUBORBITAL_HOP.md](DEMO_SUBORBITAL_HOP.md).

Sequence: vertical ascent → roll program → pitch kickover → gravity turn → burnout → coast to impact at 0 km altitude.
