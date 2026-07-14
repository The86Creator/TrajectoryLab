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
- [ ] Initialize Python package layout: `core/`, `models/`, `models/guidance/`, `data/`, `tests/`
- [ ] Add `pyproject.toml` with dependencies: `numpy`, `scipy`, `poliastro` (guidance only), `pytest`
- [ ] Add `.gitignore` for Python artifacts, virtual environments, and CSV output
- [ ] Define coding conventions: type hints, SI units, ECEF or ECI frame documented in `core/state.py`

### Phase 1 — State & Integration Foundation
- [ ] Implement `core/state.py`: `State` dataclass (position, velocity, quaternion, angular velocity), quaternion normalization and rotation helpers
- [ ] Implement `core/integrator.py`: fixed-timestep RK4 with derivative callback interface
- [ ] Unit tests: quaternion math, energy conservation on free-fall (no drag)

### Phase 2 — Environment Models
- [ ] Implement `core/environment.py`: WGS-84 constants, point-mass gravity, optional J2 perturbation
- [ ] Add simple atmosphere model (e.g. exponential or US Standard Atmosphere table)
- [ ] Validation tests: compare gravity magnitude vs. altitude; J2 effect direction sanity check

### Phase 3 — Dynamics Engine
- [ ] Implement `core/dynamics.py`: rigid-body EOMs, force/moment accumulation interface
- [ ] Support aerodynamic forces from vehicle-supplied coefficients (alpha, beta, Mach)
- [ ] Support thrust and gimbal moments from vehicle propulsion model
- [ ] Integration test: ballistic arc with known analytical approximations

### Phase 4 — Vehicle Model
- [ ] Implement `models/vehicle.py`: mass properties (including propellant burn), inertia tensor, aero lookup tables, engine thrust curve
- [ ] Define a reference vehicle config (e.g. small sounding rocket JSON/YAML)
- [ ] Tests: mass decreases with burn; thrust aligns with body axis

### Phase 5 — Navigation & Control
- [ ] Implement `core/navigation.py`: `GuidanceInterface` abstract base class
- [ ] Implement autopilot: attitude rate loops, PID moment controller, actuator limits
- [ ] Add a simple guidance stub (`models/guidance/gravity_turn.py` or `hold_attitude.py`) for closed-loop testing
- [ ] Tests: step response of autopilot; interface contract for guidance strategies

### Phase 6 — Simulator Loop
- [ ] Implement `core/simulator.py`: wire Vehicle + Guidance + Dynamics + Environment + Integrator
- [ ] Configurable timestep, duration, and initial conditions
- [ ] End-to-end test: short suborbital hop with logging enabled

### Phase 7 — Data Logger & Godot Output
- [ ] Implement `data/logger.py`: CSV schema (timestamp, pos XYZ, quat, vel, angular rates, alpha, thrust, surface deflections)
- [ ] Document CSV column spec for Godot importer
- [ ] Smoke test: run simulation, verify CSV parses and columns are consistent

### Phase 8 — Advanced Guidance (Poliastro)
- [ ] Implement Lambert targeting guidance in `models/guidance/lambert_target.py` using poliastro internally
- [ ] Keep poliastro confined to guidance modules — Core remains dependency-free of orbital libraries
- [ ] Validation: compare Lambert transfer against known two-body solution

### Phase 9 — Test Suite & CI
- [ ] Expand `tests/` with regression cases (known trajectory snapshots)
- [ ] Add GitHub Actions workflow: lint + pytest on push
- [ ] README with quickstart, architecture link, and example run command

### Suggested Directory Tree (Target)

```
TrajectoryLab/
├── ARCHITECTURE.md
├── pyproject.toml
├── README.md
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
│   └── guidance/
│       ├── __init__.py
│       ├── gravity_turn.py
│       └── lambert_target.py
├── data/
│   ├── __init__.py
│   └── logger.py
└── tests/
    ├── test_state.py
    ├── test_integrator.py
    ├── test_environment.py
    └── test_simulator.py
```

### Key Design Decisions (Locked In)

| Decision | Choice | Rationale |
|----------|--------|-----------|
| Integration method | RK4, fixed timestep | Predictable, sufficient for 6DOF; easy to debug |
| Frame | ECI for orbital; document transforms | Natural for J2 and poliastro guidance |
| Guidance coupling | Interface in Core, implementations in Models | Stable engine, swappable strategies |
| Poliastro scope | Guidance modules only | Avoids leaking orbital deps into physics core |
| Output format | CSV | Simple, Godot-friendly, human-inspectable |

### Open Questions (Resolve Before Phase 6)

1. **Reference frame for Godot export** — ECI, ECEF, or local NED? Godot scene likely wants local or ECEF.
2. **Vehicle config format** — JSON, YAML, or Python dataclass with file loader?
3. **Aero model fidelity** — lookup tables vs. analytical coefficients for v1?
4. **First demo mission** — suborbital hop, orbit insertion, or Lambert transfer demo?
