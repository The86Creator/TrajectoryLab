# TrajectoryLab Backend Engineering

Technical reference for the simulation engine: reference frames, module contracts, equations of motion, guidance/control, configuration loading, and logging. Companion to the [User Guide](USER_GUIDE.md) and [ARCHITECTURE.md](../ARCHITECTURE.md).

---

## 1. Design Goals

| Goal | How it shows up in code |
|------|-------------------------|
| Reusable physics core | `core/` has no vehicle-specific numbers |
| Swappable models | Vehicle + guidance live in `models/`, loaded from YAML |
| Stable interfaces | `GuidanceInterface` and vehicle force/thrust APIs sit in Core / Model boundaries |
| Clean viz output | `data/logger.py` writes a fixed CSV schema |
| SI everywhere | m, s, kg, N, Pa, rad (unless a field is explicitly `_deg`) |

**Layering**

```
configs/*.yaml ──► models/vehicle + models/guidance
                         │
                         ▼
              core/simulator (orchestration)
                         │
        ┌────────────────┼────────────────┐
        ▼                ▼                ▼
  dynamics ◄── environment          navigation
        │                                  │
        └──────────► integrator ◄──────────┘
                         │
                         ▼
                   data/logger ──► output/*.csv
```

---

## 2. Reference Frames and Conventions

### 2.1 Frames

| Frame | Role |
|-------|------|
| **ECI** | Integration frame; gravity; orbital elements |
| **ECEF** | Logger / Godot-oriented Earth-fixed kinematics |
| **NED** | Local north-east-down for guidance pitch/yaw construction |
| **Body** | Aero, thrust, angular rates |

**Epoch:** at simulation `t = 0`, ECI and ECEF coincide (Greenwich on +X). Earth rotation about Z is applied for ECEF transforms as `θ = Ω_earth · t`.

### 2.2 Body axes (rocket)

```
        +z  nose / thrust
        ↑
        |
   +x ←─┼─→  right
        |
        ↓ +y  down
```

Right-handed. At the pad, body axes are aligned with:

- **+x** = east  
- **+y** = north  
- **+z** = geodetic up  

### 2.3 Attitude representation

- Quaternion is **scalar-first** `(w, x, y, z)`.  
- Convention: **body → ECI**, i.e. `v_eci = R(q) @ v_body`.  
- Kinematics: `q̇ = ½ q ⊗ [0, ω_body]`.  
- CSV also stores ZYX Euler angles extracted from the body→ECI DCM (radians).

### 2.4 Guidance angles

| Angle | Definition |
|-------|------------|
| Pitch | From **local horizon**: `π/2` = vertical, `0` = horizontal |
| Yaw / azimuth | `0` = north, `π/2` = east |
| Roll | Commanded in guidance; autopilot currently **rate-damps** roll only (no roll-attitude tracker in v1) |

Desired thrust direction from pitch/azimuth:

```text
up     = geodetic up (ECI)
horiz  = cos(yaw)·north + sin(yaw)·east
dir    = sin(pitch)·up + cos(pitch)·horiz
```

### 2.5 Atmosphere-relative velocity

Aero uses **co-rotating atmosphere** (no wind):

```text
v_air_eci = v_eci − ω_earth × r_eci
v_body    = R(q)ᵀ @ v_air_eci
```

Using inertial velocity alone would inject ~Earth-rotation speed as false sideslip at liftoff.

---

## 3. State Vector

Defined in `core/state.py`.

```text
State:
  position_eci          ℝ³   [m]
  velocity_eci          ℝ³   [m/s]
  quaternion            ℝ⁴   body→ECI
  angular_velocity_body ℝ³   [rad/s]
  mass                  ℝ    [kg]
  time                  ℝ    [s]
```

**Integrator packing** (13 elements; mass held outside RK4):

```text
y = [ r(3), v(3), q(4), ω(3) ]
```

Helpers: normalize / multiply / conjugate, DCM↔quat, rotate body↔ECI, two-vector alignment, ZYX Euler extraction.

---

## 4. Core Modules

### 4.1 `core/integrator.py`

Fixed-step classical RK4:

```text
k1 = f(t, y)
k2 = f(t + dt/2, y + dt·k1/2)
k3 = f(t + dt/2, y + dt·k2/2)
k4 = f(t + dt,   y + dt·k3)
y⁺ = y + (dt/6)(k1 + 2k2 + 2k3 + k4)
```

Default mission `dt` is typically `0.02` s. Inside each derivative evaluation the simulator renormalizes `q` and soft-clips `‖ω‖` components to keep substeps sane.

### 4.2 `core/environment.py`

| Capability | Implementation |
|------------|----------------|
| WGS-84 | Equatorial radius, flattening, eccentricity |
| Gravity | Point-mass `−μ r / ‖r‖³`; optional J2 augmentation |
| Atmosphere | Exponential: ρ = ρ₀ exp(−h / H), H = 8500 m; density → 0 above ~86 km |
| Geodetic | `geodetic_to_ecef`, Bowring `ecef_to_geodetic` |
| NED basis | Rows = north, east, down in ECEF |
| ECI↔ECEF | Rotation about Z by `Ω t`; velocity accounts for `ω × r` |

`Environment(use_j2=True|False)` exposes `gravity()`, `atmosphere()`, `altitude()`.

**Note:** J2 currently evaluates using the ECI position vector directly (acceptable for short flights near epoch; not a full ECEF-fixed harmonic model).

### 4.3 `core/dynamics.py`

Per evaluation:

1. Sample atmosphere at current altitude.  
2. Compute air-relative body velocity.  
3. Query vehicle aero → `F_aero_body`, `M_aero_body`.  
4. Query propulsion → `F_thrust_body`, `M_thrust_body`, `mdot`.  
5. `F_eci = R(q) (F_aero + F_thrust) + m g_eci`.  
6. Translational: `ṙ = v`, `v̇ = F_eci / m`.  
7. Rotational (body): `I ω̇ = M − ω × (I ω)` with diagonal `I` from the vehicle.

Returns a `DynamicsResult` used both for integration and for logging (α, β, Mach, q̄, drag/lift/side, thrust).

### 4.4 `core/navigation.py`

**`GuidanceInterface`**

```python
class GuidanceInterface(ABC):
    def compute(self, state: State, t: float) -> GuidanceCommand: ...
```

`GuidanceCommand`: `pitch_rad`, `yaw_rad`, `roll_rad`, `throttle`, `phase`.

**Autopilot (v1 - ideal moment controller)**

- Aligns body +z with a desired ECI unit vector.
- Cascaded attitude to rate PID, then M = I*alpha_cmd + omega x (I*omega).
- Abstracts fins / ACS / TVC; control torques applied directly in body frame.
- Aero moments zeroed for v1 (drag/lift forces still act); real actuators later.
- Gravity-turn / coast point +z along air-relative velocity so alpha/beta stay near zero.

### 4.5 `core/simulator.py`

Orchestrates one closed-loop step:

```text
while t < max_time:
    if t > 1 and altitude ≤ 0: break
    cmd = guidance.compute(state, t)
    d_des = desired_thrust_dir(state, cmd)   # see below
    actuators = autopilot.update(state, cmd, d_des, dt)
    vehicle.set_actuators(...)
    optionally log
    y ← RK4(dynamics.derivatives)
    vehicle.burn(mdot, dt)                  # Euler mass update
    state ← from_vector(y); normalize q
```

**Desired thrust direction**

| Phase | Direction |
|-------|-----------|
| `gravity_turn`, `coast` | Unit inertial velocity (if \|V\| > 10 m/s), else local up |
| Other phases | `pitch_yaw_to_eci_direction(cmd.pitch, cmd.yaw)` |

**Initial conditions**

- Geodetic launch site → ECEF → ECI position.  
- Ground-relative ECEF velocity = 0 → inertial ECI velocity (includes Earth rotation).  
- Pad attitude: east / north / up as body x / y / z.  
- `ω = 0`, `mass = dry + propellant`.

---

## 5. Model Layer

### 5.1 Vehicle (`models/vehicle.py`)

`load_vehicle(path)` parses YAML into:

- Mass properties + diagonal inertia (scales lightly with remaining propellant)  
- `AnalyticalAero` instance  
- `SolidMotor` instance  

Actuators:

- Fin pitch/yaw stored on the vehicle and converted to approximate aero moments  
- Gimbal angles forwarded to the motor  

Fin moment model (about CG):

```text
M_fin = q̄ S L [ Cl_δ · δ_pitch,  Cl_δ · δ_yaw,  0 ]
Cl_δ = 0.5 / rad
```

### 5.2 Aerodynamics (`models/aero/analytical_coeffs.py`)

From air-relative body velocity `(u, v, w)`:

```text
α = atan2(v, w)     # pitch plane (y–z)
β = atan2(u, w)     # yaw plane (x–z)
```

Coefficients:

```text
Cd = Cd0 + Cd_α (α² + β²)
Cl = Cl_α α
Cy = Cy_β β
```

Forces (body):

```text
F = −Cd q̄ S v̂  +  [0, −Cl q̄ S, 0]  +  [−Cy q̄ S, 0, 0]
```

Moments (body), with nondimensional rates `p̂,q̂,r̂ = ½ ω L / V`:

| Moment | Axis | Formula |
|--------|------|---------|
| Pitch Mx | x | `Cm_α α + Cm_q q̂` |
| Yaw My | y | `−Cn_β β + Cn_r r̂` |
| Roll Mz | z | `Cl_p p̂` |

**Sign notes (important)**

- YAML `Cm_α < 0` ⇒ statically stable in pitch for this body frame.  
- YAML `Cn_β` uses an aircraft-style negative “stable” value; the implementation applies `−Cn_β·β` on body **y** so weathercock stability matches the z-forward frame.  
- Keep rate-damping derivatives mild relative to `dt` — explicit RK4 can go unstable if roll/pitch damping is too stiff.

### 5.3 Propulsion (`models/propulsion/solid_motor.py`)

- Constant thrust magnitude for `0 ≤ t < burn_time_s`.  
- `mdot = thrust / (Isp · g₀)` when Isp > 0.  
- Thrust direction: nominally **+z**, tilted by gimbal pitch (about y) and yaw (about x).  
- Moment: `r_offset × F_thrust`.

No atmospheric pressure correction and no thrust–time table in v1.

### 5.4 Guidance (`models/guidance/`)

| Module | Role |
|--------|------|
| `hold_attitude.py` | Fixed pitch/yaw/roll commands |
| `roll_program.py` | Vertical pitch + target roll |
| `pitch_kickover.py` | Smoothstep pitch ramp |
| `gravity_turn.py` | Pitch from `asin(v̂·up)`; yaw from horizontal velocity |
| `suborbital_hop.py` | Phase state machine wiring the above |

**Phase machine (while burning)**

```text
t < t_roll                         → vertical
t_roll ≤ t < t_kickover            → roll
t_kickover ≤ t < t_kickover+Δt     → kickover
else                               → gravity_turn
t ≥ burn_time                      → coast
```

`load_mission(path, burn_time_s=...)` reads the `mission:` YAML block; burn time is injected from the vehicle so coast starts at motor burnout.

---

## 6. Logging and Orbital Elements

`data/logger.py` writes a headered CSV with a fixed column list (`COLUMNS`).  
**Full per-column spec:** [CSV_COLUMNS.md](CSV_COLUMNS.md).

Each row includes:

- Dual-frame kinematics (ECI + ECEF)  
- Attitude, rates, atmosphere, mass, thrust, actuators, guidance  
- Osculating classical elements from ECI `r, v`:

```text
ε = ½v² − μ/r
a = −μ / (2ε)          # may be negative (hyperbolic)
e, i, Ω, ω, ν          # standard two-body set
ra, rp                 # apogee/perigee radii when defined
```

For suborbital coasts, expect `e > 1` or high eccentricity and treat elements as **diagnostics**, not Keplerian truth under drag/thrust.

**Implementation vs ARCHITECTURE.md:** dedicated NED position/velocity columns and ECEF quaternions are specified in the architecture doc but not yet emitted by the logger. ECI quaternion + geodetic lat/lon/alt cover most analysis needs today.

---

## 7. Configuration Loading

### Vehicle YAML → objects

```text
vehicle:     → Vehicle mass / inertia / geometry fields
propulsion:  → SolidMotor(thrust_n, burn_time_s, isp_s, offset)
aero:        → AnalyticalAero(Cd0, Cm_alpha, ...)
```

String `model:` fields are documentation / future import hooks; v1 constructs the known classes directly.

### Mission YAML → guidance + SimConfig

```text
mission:      → SuborbitalHopGuidance timings / angles
launch:       → lat/lon/alt/azimuth for ICs
simulation:   → dt, max_time_s, log_every, use_j2, output_csv
```

---

## 8. Numerical and Modeling Limitations (v1)

| Area | Limitation |
|------|------------|
| Integration | Fixed RK4; mass updated with Euler outside the Butcher step |
| Inertia | Diagonal only; simple propellant scale factor |
| Aero | Analytical coeffs; no Mach tables / DATCOM |
| Propulsion | Constant vacuum thrust; no nozzle pressure thrust |
| Atmosphere | Exponential, not full US Standard Atmosphere |
| Wind | None |
| Autopilot | No roll-attitude tracker; fin model is a moment surrogate |
| Geometry fields | `cg_offset_m`, diameter largely unused in force arms |
| Staging | Not supported |
| Orbital guidance | Poliastro / Lambert not implemented yet |
| J2 | Approximate (ECI position used directly) |

These are intentional v1 cuts so the Core/Model split and the suborbital hop demo stay understandable.

---

## 9. Extension Points

| Want to add… | Where to plug in |
|--------------|------------------|
| New guidance law | Implement `GuidanceInterface` under `models/guidance/` |
| Lookup-table aero | New class with same `evaluate(v_body, ω, ρ, a)` contract; point YAML `aero.model` at it later |
| Thrust curve | Extend `SolidMotor.thrust_magnitude(t)` or add a table loader |
| Better autopilot | Replace / extend `Autopilot` in `core/navigation.py` |
| Extra CSV fields | Append to `COLUMNS` and `Logger.log_state` |
| New demo mission | New YAML + guidance state machine; keep Core unchanged |

**Hard rule:** do not import poliastro (or other mission libraries) into `core/`. Keep orbital tooling inside guidance modules.

---

## 10. Testing Map

| Test module | Intent |
|-------------|--------|
| `test_state.py` | Quaternion algebra / rotations |
| `test_integrator.py` | RK4 accuracy; free-fall energy conservation |
| `test_environment.py` | Geodetic round-trip; gravity; atmosphere lapse |
| `test_dynamics.py` | Vehicle load, burn, thrust axis, derivative shape |
| `test_navigation.py` | Phase transitions, kickover monotonicity, finite actuators |
| `test_simulator.py` | Short end-to-end run writes a parseable CSV |

Run with:

```bash
pytest
```

---

## 11. File Map (Backend-Relevant)

```text
core/state.py            State + quaternion math
core/integrator.py       RK4
core/environment.py      Earth models + frames
core/dynamics.py         6DOF EOMs
core/navigation.py       Guidance ABC + autopilot
core/simulator.py        Main loop + CLI
models/vehicle.py        YAML vehicle aggregate
models/aero/…            Analytical aero
models/propulsion/…      Solid motor
models/guidance/…        Mission strategies
data/logger.py           CSV + osculating elements
configs/*.yaml           User-facing inputs
analysis/plotter.py      Post-run GUI (not part of the engine loop)
```

---

## 12. Related Documents

- [USER_GUIDE.md](USER_GUIDE.md) — install, configure, run, plot  
- [ARCHITECTURE.md](../ARCHITECTURE.md) — layered plan, decisions, roadmap  
- [DEMO_SUBORBITAL_HOP.md](../DEMO_SUBORBITAL_HOP.md) — demo mission definition  
