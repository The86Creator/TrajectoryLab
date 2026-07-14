# Demo Mission — Suborbital Hop

**Purpose**  
First end-to-end simulation target. Validates the full Core + Model stack with a realistic sounding-rocket style ascent, active guidance, burnout, and ballistic coast to impact.

**Vehicle**  
Single-stage rocket. No staging, no payload separation.

---

## Flight Profile Overview

```
Altitude
    │
    │         ╭── coast ──╮
    │        ╱             ╲
    │       ╱  gravity turn ╲
    │      ╱                 ╲
    │     ╱                   ╲ impact
    │    ╱ vertical + kickover ╲
    └────┴────────────────────────▶ time
         │   │        │      │
         │   │        │      └── burnout → coast until h = 0
         │   │        └── gravity turn guidance
         │   └── pitch kickover
         └── roll program (after a few seconds)
```

---

## Mission Phases

| Phase | Name | Trigger | Guidance Behavior |
|-------|------|---------|-------------------|
| 0 | **Pad / Vertical Ascent** | `t = 0` (liftoff) | Hold vertical (pitch = 90° from local horizon, or thrust along initial up vector). No roll command yet. |
| 1 | **Roll Program** | `t ≥ t_roll` (e.g. 3 s) | Command constant roll rate or fixed roll angle to orient fins/azimuth for the upcoming turn. |
| 2 | **Pitch Kickover** | `t ≥ t_kickover` (e.g. 5–8 s) | Smooth pitch-over maneuver: rotate from vertical toward target pitch angle (e.g. 80° → 45° over a few seconds). Initiates the gravity turn. |
| 3 | **Gravity Turn** | Kickover complete (or blended in) | Classic gravity turn: command pitch to follow velocity vector (or a biased variant), letting drag/gravity shape the trajectory. Active until burnout. |
| 4 | **Coast** | `thrust = 0` (burnout) | No thrust. Passive ballistic flight under gravity + drag + J2. |
| 5 | **Impact / Terminate** | `altitude ≤ 0` km | End simulation. Log impact time, position, velocity. |

### Phase Timing (Initial Defaults — Tune in YAML)

| Parameter | Default | Notes |
|-----------|---------|-------|
| `t_roll` | 3.0 s | Start roll program after clearing pad / tower zone |
| `t_kickover` | 6.0 s | Begin pitch-over; adjust based on dynamic pressure |
| `kickover_duration` | 4.0 s | Smooth S-curve or linear pitch ramp |
| `kickover_target_pitch` | 45° | From local horizon; gravity turn takes over from here |
| `burnout_time` | ~60–90 s | Driven by propellant mass and thrust curve in vehicle YAML |

---

## Guidance Module Breakdown

Each phase maps to a composable guidance strategy (or a single state-machine guidance module):

```
models/guidance/suborbital_hop.py   # mission state machine
models/guidance/hold_attitude.py    # Phase 0 — vertical hold
models/guidance/roll_program.py     # Phase 1 — roll command
models/guidance/pitch_kickover.py   # Phase 2 — kickover maneuver
models/guidance/gravity_turn.py     # Phase 3 — velocity-aligned pitch
```

The suborbital hop module owns the phase transitions and delegates to the appropriate strategy each timestep.

---

## Initial Conditions

| Parameter | Value |
|-----------|-------|
| Launch site | Configurable lat/lon/alt in vehicle YAML (default: equator, sea level) |
| Initial attitude | Vertical (body z-axis aligned with local up) |
| Initial velocity | 0 m/s (ground launch) |
| Initial angular rate | 0 rad/s |
| Launch azimuth | Configurable (default: 90° east) |

---

## Termination Conditions

Simulation ends when **any** of:

1. Altitude ≤ 0 km (primary — impact)
2. Max simulation time exceeded (safety cutoff, e.g. 600 s)
3. Numerical divergence detected (optional guard)

---

## Success Criteria

- [ ] Rocket clears pad vertically without tumbling
- [ ] Roll program executes at commanded time
- [ ] Pitch kickover is smooth (no attitude discontinuities)
- [ ] Gravity turn tracks velocity vector through burnout
- [ ] Coast phase follows ballistic arc
- [ ] Impact occurs at altitude ≈ 0 km
- [ ] CSV log contains full trajectory for Godot playback
- [ ] Apogee altitude is reasonable for vehicle sizing (order-of-magnitude check)

---

## Vehicle Sizing (Placeholder)

Exact numbers TBD in `configs/sounding_rocket.yaml`. Rough targets for a small sounding rocket:

| Property | Target |
|----------|--------|
| Dry mass | ~50–100 kg |
| Propellant mass | ~100–200 kg |
| Thrust (sea level) | ~5–15 kN |
| Burn time | ~60–90 s |
| Expected apogee | ~50–150 km (suborbital) |

---

## Config Files

```
configs/
├── sounding_rocket.yaml      # vehicle: mass, inertia, aero refs, propulsion
└── suborbital_hop.yaml       # mission: phase timings, kickover angles, launch site
```

---

## Related Docs

- [ARCHITECTURE.md](ARCHITECTURE.md) — system design and implementation plan
- CSV column spec — see **Logger Output** section in ARCHITECTURE.md
