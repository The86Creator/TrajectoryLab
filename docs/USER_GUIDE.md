# TrajectoryLab User Guide

This guide covers installing TrajectoryLab, configuring a vehicle and mission, running a simulation, reading the CSV output, and plotting results.

For system design and physics internals, see [BACKEND.md](BACKEND.md). For the high-level architecture plan, see [ARCHITECTURE.md](../ARCHITECTURE.md).

---

## What TrajectoryLab Does

TrajectoryLab is a modular **6DOF rocket simulator**. It integrates rigid-body motion under gravity, atmosphere, aerodynamics, thrust, and closed-loop guidance/control, then writes a time-history CSV for analysis or Godot visualization.

The first built-in mission is a **suborbital hop**:

1. Vertical ascent  
2. Roll program  
3. Pitch kickover  
4. Gravity turn until burnout  
5. Coast until altitude returns to ~0 km  

---

## Requirements

- Python **3.10+**
- Windows, macOS, or Linux
- Optional: a desktop display for the plotter GUI (Tkinter + matplotlib)

---

## Install

From the repository root:

```bash
python -m pip install -e ".[dev]"
```

That installs TrajectoryLab in editable mode with:

| Package | Used for |
|---------|----------|
| `numpy`, `scipy` | Numerics |
| `PyYAML` | Config files |
| `matplotlib` | Plotter GUI |
| `pytest` | Tests (`[dev]`) |

Optional future guidance stack (not required for the suborbital hop):

```bash
python -m pip install -e ".[guidance]"
```

---

## Quick Start

```bash
# Run the default suborbital hop
python -m core.simulator --config configs/suborbital_hop.yaml

# Or use the installed CLI
trajectorylab --config configs/suborbital_hop.yaml

# Plot the results
python -m analysis.plotter
```

Default log path: `output/suborbital_hop.csv`

You should see a short status line when the sim finishes, for example:

```text
Simulation complete: t=519.0s, final_alt=-2.1m, max_alt=247.6km, log=output\suborbital_hop.csv
```

---

## Command-Line Options

```text
python -m core.simulator [OPTIONS]

  --config PATH    Simulation YAML (default: configs/suborbital_hop.yaml)
  --output PATH    Override CSV output path
```

Examples:

```bash
python -m core.simulator
python -m core.simulator --config configs/suborbital_hop.yaml --output output/run_a.csv
```

---

## Configuration File

All inputs live in one YAML: **`configs/suborbital_hop.yaml`**

Sections:

| Section | Contents |
|---------|----------|
| `vehicle` | Mass, inertia, geometry |
| `propulsion` | Thrust, burn time, Isp |
| `aero` | Analytical coefficients |
| `mission` | Guidance phase timings and angles |
| `launch` | Launch site lat/lon/alt/azimuth |
| `simulation` | Timestep, duration, logging, output path |

### `vehicle`

| Field | Meaning |
|-------|---------|
| `vehicle.dry_mass_kg` | Structural mass [kg] |
| `vehicle.propellant_mass_kg` | Initial propellant [kg] |
| `vehicle.inertia_dry` | Principal inertias `[Ixx, Iyy, Izz]` [kg·m²] |
| `vehicle.body_diameter_m` | Body diameter [m] (stored for reference) |
| `vehicle.body_length_m` | Body length [m] |
| `vehicle.cg_offset_m` | CG from nose tip [m] (stored for reference) |
| `propulsion.thrust_n` | Constant thrust [N] while burning |
| `propulsion.burn_time_s` | Burn duration [s] |
| `propulsion.isp_s` | Specific impulse [s] → mass-flow rate |
| `propulsion.thrust_offset_body` | Thrust application point in body axes [m] |
| `aero.Cd0`, `Cd_alpha`, `Cl_alpha`, `Cm_alpha`, … | Analytical aero coefficients |
| `aero.ref_area_m2`, `ref_length_m` | Reference area / length for aero scaling |

**Tips**

- Higher thrust or longer burn → higher apogee.  
- More negative `Cm_alpha` → more statically stable (harder to tip).  
- `burn_time_s` also ends powered flight for the guidance state machine.

### `propulsion` / `aero`

See field tables below (same file).

### `mission`

| Field | Meaning |
|-------|---------|
| `mission.t_roll` | Time to start roll program [s] |
| `mission.t_kickover` | Time to start pitch kickover [s] |
| `mission.kickover_duration` | Length of pitch-over ramp [s] |
| `mission.kickover_target_pitch_deg` | Pitch from horizon after kickover [°] (`90` = vertical, `0` = horizontal) |
| `mission.launch_azimuth_deg` | Launch heading [°] (`90` = east) |
| `mission.target_roll_deg` | Commanded roll [°] |
| `launch.lat_deg`, `lon_deg`, `alt_m` | Launch site |
| `launch.azimuth_deg` | Launch azimuth used for pad orientation |
| `simulation.dt` | Fixed integrator step [s] |
| `simulation.max_time_s` | Hard time limit [s] |
| `simulation.log_every` | Write a CSV row every N steps |
| `simulation.use_j2` | Enable J2 gravity perturbation |
| `simulation.output_csv` | Default output path |

**Tips**

- Shallower kickover (e.g. `25–35°`) produces a more arched trajectory that returns to Earth sooner.  
- Very vertical profiles can reach high altitude and take a long time to come down (or hit `max_time_s` first).  
- Smaller `dt` (e.g. `0.01`) is more accurate but slower.

---

## Flight Phases (Suborbital Hop)

| Phase | When | What guidance does |
|-------|------|--------------------|
| `vertical` | `t < t_roll` | Hold vertical |
| `roll` | until `t_kickover` | Hold vertical, command roll |
| `kickover` | for `kickover_duration` | Smooth pitch-down toward target pitch |
| `gravity_turn` | until burnout | Follow velocity vector |
| `coast` | after burnout | No thrust; still track velocity for attitude |

Simulation stops when **any** of these is true:

1. Altitude ≤ 0 m (after the first second) — impact  
2. `t ≥ max_time_s` — safety cutoff  
3. Numerical divergence (non-finite state)

---

## CSV Output

Each logged row is one snapshot of the vehicle state. Column groups:

| Group | Example columns |
|-------|-----------------|
| Time | `time_s` |
| ECEF motion | `pos_ecef_x/y/z`, `vel_ecef_x/y/z` |
| ECI motion | `pos_eci_x/y/z`, `vel_eci_x/y/z` |
| Attitude | `quat_w/x/y/z`, `euler_roll/pitch/yaw` |
| Rates | `omega_x/y/z` |
| Atmosphere / aero | `altitude_m`, `lat_deg`, `lon_deg`, `mach`, `q_bar_pa`, `alpha_deg`, `beta_deg` |
| Propulsion | `mass_kg`, `thrust_n`, `thrust_mdot_kg_s` |
| Control | `fin_pitch_deg`, `fin_yaw_deg`, `gimbal_pitch_deg`, `gimbal_yaw_deg` |
| Guidance | `guidance_phase`, `cmd_pitch_deg`, `cmd_yaw_deg`, `cmd_roll_deg` |
| Loads | `accel_body_x/y/z`, `drag_n`, `lift_n`, `side_force_n` |
| Orbit (osculating) | `sma_m`, `ecc`, `inc_deg`, `apogee_m`, `perigee_m`, `specific_energy_j_kg`, … |

Full column definitions (units, frames, meanings): [docs/CSV_COLUMNS.md](docs/CSV_COLUMNS.md).  
Authoritative column order in code: `data/logger.py` → `COLUMNS`.

**Useful plots**

| X | Y | Shows |
|---|---|--------|
| `time_s` | `altitude_m` | Ascent / apogee / descent |
| `time_s` | `mach` | Speed history |
| `time_s` | `q_bar_pa` | Dynamic pressure |
| `time_s` | `alpha_deg` | Angle of attack |
| `time_s` | `thrust_n` | Burn / coast |
| `time_s` | `mass_kg` | Propellant depletion |
| `lon_deg` | `lat_deg` | Ground track (approximate) |

---

## Using the Plotter

```bash
python -m analysis.plotter
# or
trajectorylab-plot
```

1. The GUI lists CSV files in `output/` (and `outputs/` if that folder exists).  
2. Pick a file, or **Browse…** to open one elsewhere.  
3. Choose **X axis** and **Y axis** (optional **Y2** on a second scale).  
4. Click **Plot**. Use the toolbar to zoom, pan, or save a figure.  
5. **Refresh** reloads the file list after a new simulation.

Defaults: X = `time_s`, Y = `altitude_m`.

Non-numeric columns (e.g. `guidance_phase`) cannot be plotted directly.

---

## Units

Everything in the engine and configs is **SI** unless a field name says otherwise:

| Quantity | Unit |
|----------|------|
| Length / altitude | m |
| Time | s |
| Mass | kg |
| Force | N |
| Pressure / dynamic pressure | Pa |
| Angles in YAML / CSV guidance cmds | degrees (field name ends in `_deg`) |
| Angles inside core state / Euler CSV | radians (`euler_*`) |
| Angular rates | rad/s |

---

## Running Tests

```bash
pytest
```

This checks quaternion math, integrator energy conservation, environment transforms, vehicle burn, guidance phase transitions, and a short simulator smoke test.

---

## Typical Workflow

1. Edit `configs/suborbital_hop.yaml`.  
2. Run the simulator; note the printed max altitude and final time.  
3. Open `python -m analysis.plotter` and inspect `altitude_m`, `alpha_deg`, `q_bar_pa`, and `guidance_phase` transitions.  
4. Tune kickover angle / burn time until apogee and impact look right.  
5. Keep the CSV for Godot playback or further analysis.

---

## Troubleshooting

| Symptom | Likely cause | What to try |
|---------|--------------|-------------|
| Sim ends in a few seconds near the pad | Vehicle tipped / control saturated | Check `Cm_alpha` (more negative), reduce fin authority, plot `alpha_deg` |
| Never returns to Earth before `max_time_s` | Too vertical / too much Δv | Lower thrust or burn time; kick over earlier / shallower |
| Empty plotter file list | No CSVs yet | Run a simulation, or Browse to a CSV |
| Plot says “no numeric data” | Categorical column selected | Pick numeric columns like `altitude_m` |
| Apogee much higher than expected | High T/W and long burn | Reduce `thrust_n` or `burn_time_s` |

---

## Related Docs

- [BACKEND.md](BACKEND.md) — frames, modules, equations, data flow  
- [ARCHITECTURE.md](../ARCHITECTURE.md) — layered design and roadmap  
- [DEMO_SUBORBITAL_HOP.md](../DEMO_SUBORBITAL_HOP.md) — demo mission profile  
