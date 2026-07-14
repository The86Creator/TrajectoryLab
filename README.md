# TrajectoryLab

Modular **6DOF rocket simulator** for orbital and suborbital trajectories.

Core physics and control stay reusable; vehicle data and guidance strategies are swappable. Simulation output is a standardized CSV for Godot visualization.

## Quickstart

```bash
python -m pip install -e ".[dev]"
pytest
python -m core.simulator --config configs/suborbital_hop.yaml
python -m analysis.plotter
```

Output CSV: `output/suborbital_hop.csv`

Open the plotter GUI to pick that CSV and plot any column against any other (e.g. `altitude_m` vs `time_s`).

## Docs

- [docs/USER_GUIDE.md](docs/USER_GUIDE.md) — install, configure, run, plot
- [docs/BACKEND.md](docs/BACKEND.md) — frames, modules, equations, extension points
- [docs/CSV_COLUMNS.md](docs/CSV_COLUMNS.md) — CSV output column reference
- [ARCHITECTURE.md](ARCHITECTURE.md) — layered design, CSV columns, implementation plan
- [DEMO_SUBORBITAL_HOP.md](DEMO_SUBORBITAL_HOP.md) — first demo mission profile

## Layout

```
core/           # engine (state, integrator, environment, dynamics, navigation, simulator)
models/         # vehicle, aero, propulsion, guidance
data/           # CSV logger
analysis/       # CSV plotter GUI
docs/           # user guide + backend engineering docs
configs/        # YAML vehicle + mission configs
output/         # simulation CSV logs
tests/
```

## Design snapshot

| Item | Choice |
|------|--------|
| Dynamics frame | ECI |
| Integration | Fixed-step RK4 |
| Config | YAML + Python model refs |
| Aero (v1) | Analytical coefficients |
| First demo | Suborbital hop |
