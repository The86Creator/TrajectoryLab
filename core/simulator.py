"""Main simulation loop: Vehicle + Guidance + Core systems."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from numpy.typing import NDArray

from core.dynamics import Dynamics
from core.environment import (
    Environment,
    ecef_to_eci,
    eci_to_ecef,
    ecef_to_geodetic,
    earth_rotation_matrix,
    geodetic_surface_distance,
    geodetic_to_ecef,
    ned_basis,
    velocity_ecef_to_eci,
)
from core.integrator import RK4Integrator
from core.navigation import (
    Autopilot,
    GuidanceCommand,
    local_vertical_eci,
    pitch_yaw_to_eci_direction,
)
from core.state import State, normalize_quaternion, quaternion_from_dcm
from data.logger import Logger
from models.guidance.suborbital_hop import SuborbitalHopGuidance, load_mission
from models.vehicle import Vehicle, load_vehicle


@dataclass
class SimConfig:
    dt: float = 0.01
    max_time_s: float = 600.0
    log_every: int = 1
    use_j2: bool = True
    output_csv: Path = Path("output/suborbital_hop.csv")


def load_sim_config(mission_path: Path, overrides: dict[str, Any] | None = None) -> SimConfig:
    with open(mission_path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    sim = cfg.get("simulation", {})
    if overrides:
        sim.update(overrides)
    return SimConfig(
        dt=float(sim.get("dt", 0.01)),
        max_time_s=float(sim.get("max_time_s", 600.0)),
        log_every=int(sim.get("log_every", 1)),
        use_j2=bool(sim.get("use_j2", True)),
        output_csv=Path(sim.get("output_csv", "output/suborbital_hop.csv")),
    )


def initial_state_from_launch(
    vehicle: Vehicle,
    lat_deg: float,
    lon_deg: float,
    alt_m: float,
    azimuth_deg: float,
) -> State:
    """Pad state: vertical, zero inertial ground-relative velocity."""
    lat = np.radians(lat_deg)
    lon = np.radians(lon_deg)
    r_ecef = geodetic_to_ecef(lat, lon, alt_m)
    # Stationary on rotating Earth → ECEF velocity 0
    v_ecef = np.zeros(3, dtype=np.float64)
    t0 = 0.0
    r_eci = ecef_to_eci(r_ecef, t0)
    v_eci = velocity_ecef_to_eci(r_ecef, v_ecef, t0)

    # Body +z along local up; +x along east; build DCM body→ECI
    ned = ned_basis(lat, lon)
    R_ecef_from_ned = ned.T  # columns: N,E,D in ECEF
    # Body: x=east, y=north, z=up (right-handed, thrust along local vertical)
    east = ned[1]
    north = ned[0]
    down = ned[2]
    up = -down
    body_x_ecef = east
    body_y_ecef = north
    body_z_ecef = up
    dcm_ecef = np.column_stack([body_x_ecef, body_y_ecef, body_z_ecef])
    if np.linalg.det(dcm_ecef) < 0:
        raise RuntimeError("Body DCM is left-handed; check axis construction")
    R = earth_rotation_matrix(t0).T  # ECEF → ECI
    dcm_eci = R @ dcm_ecef
    q = quaternion_from_dcm(dcm_eci)

    return State(
        position_eci=r_eci,
        velocity_eci=v_eci,
        quaternion=normalize_quaternion(q),
        angular_velocity_body=np.zeros(3, dtype=np.float64),
        mass=vehicle.mass,
        time=0.0,
    )


class Simulator:
    def __init__(
        self,
        vehicle: Vehicle,
        guidance: SuborbitalHopGuidance,
        config: SimConfig,
        launch: dict[str, float] | None = None,
    ) -> None:
        self.vehicle = vehicle
        self.guidance = guidance
        self.config = config
        self.environment = Environment(use_j2=config.use_j2)
        self.dynamics = Dynamics(vehicle=vehicle, environment=self.environment)
        self.integrator = RK4Integrator(dt=config.dt)
        self.autopilot = Autopilot()
        launch = launch or {}
        self.lat_deg = float(launch.get("lat_deg", 0.0))
        self.lon_deg = float(launch.get("lon_deg", 0.0))
        self.alt_m = float(launch.get("alt_m", 0.0))
        self.azimuth_deg = float(launch.get("azimuth_deg", guidance.launch_azimuth_deg))

    def run(self) -> Path:
        self.vehicle.reset()
        self.autopilot.reset()
        state = initial_state_from_launch(
            self.vehicle,
            self.lat_deg,
            self.lon_deg,
            self.alt_m,
            self.azimuth_deg,
        )

        logger = Logger(self.config.output_csv)
        logger.open()
        step = 0
        max_alt = self.environment.altitude(state.position_eci, state.time)
        r_ecef = eci_to_ecef(state.position_eci, state.time)
        prev_lat, prev_lon, _ = ecef_to_geodetic(r_ecef)
        cumulative_ground_range_m = 0.0

        try:
            while state.time < self.config.max_time_s:
                alt = self.environment.altitude(state.position_eci, state.time)
                max_alt = max(max_alt, alt)
                if state.time > 1.0 and alt <= 0.0:
                    break

                cmd = self.guidance.compute(state, state.time)
                desired_z = self._desired_thrust_dir(state, cmd)
                actuators = self.autopilot.update(
                    state,
                    cmd,
                    desired_z,
                    self.config.dt,
                    self.vehicle.inertia(),
                )
                self.vehicle.set_control_moment(actuators.control_moment_body)

                if step % self.config.log_every == 0:
                    dyn = self.dynamics.evaluate(state)
                    logger.log_state(
                        state,
                        phase=cmd.phase,
                        cmd_pitch_deg=np.degrees(cmd.pitch_rad),
                        cmd_yaw_deg=np.degrees(cmd.yaw_rad),
                        cmd_roll_deg=np.degrees(cmd.roll_rad),
                        fin_pitch_deg=np.degrees(actuators.fin_pitch_rad),
                        fin_yaw_deg=np.degrees(actuators.fin_yaw_rad),
                        gimbal_pitch_deg=np.degrees(actuators.gimbal_pitch_rad),
                        gimbal_yaw_deg=np.degrees(actuators.gimbal_yaw_rad),
                        mach=dyn.mach,
                        q_bar_pa=dyn.q_bar_pa,
                        alpha_deg=dyn.alpha_deg,
                        beta_deg=dyn.beta_deg,
                        thrust_n=dyn.thrust_n,
                        mdot=dyn.mdot_kg_s,
                        accel_body=dyn.accel_body,
                        drag_n=dyn.drag_n,
                        lift_n=dyn.lift_n,
                        side_force_n=dyn.side_force_n,
                        ground_range_m=cumulative_ground_range_m,
                    )

                mass = state.mass

                def f(t: float, y: NDArray[np.float64]) -> NDArray[np.float64]:
                    y = y.copy()
                    y[6:10] = normalize_quaternion(y[6:10])
                    # Soft-limit body rates to keep RK4 substeps sane
                    rate_cap = 10.0  # rad/s
                    y[10:13] = np.clip(y[10:13], -rate_cap, rate_cap)
                    s = State.from_vector(y, mass=mass, time=t)
                    return self.dynamics.derivatives(s)

                y = state.as_vector()
                y_next = self.integrator.step(f, state.time, y)
                # Mass update outside RK4 (simple Euler)
                thrust = self.vehicle.thrust(state.time)
                self.vehicle.burn(thrust.mdot_kg_s, self.config.dt)

                state = State.from_vector(
                    y_next, mass=self.vehicle.mass, time=state.time + self.config.dt
                )
                state.quaternion = normalize_quaternion(state.quaternion)

                r_ecef = eci_to_ecef(state.position_eci, state.time)
                lat, lon, _ = ecef_to_geodetic(r_ecef)
                cumulative_ground_range_m += geodetic_surface_distance(
                    prev_lat, prev_lon, lat, lon
                )
                prev_lat, prev_lon = lat, lon

                step += 1

                if not np.all(np.isfinite(state.as_vector())):
                    raise RuntimeError(f"Numerical divergence at t={state.time:.3f}s")
        finally:
            logger.close()

        print(
            f"Simulation complete: t={state.time:.1f}s, "
            f"final_alt={self.environment.altitude(state.position_eci, state.time):.1f}m, "
            f"max_alt={max_alt/1000:.1f}km, "
            f"log={self.config.output_csv}"
        )
        return self.config.output_csv

    def _desired_thrust_dir(self, state: State, cmd: GuidanceCommand) -> NDArray[np.float64]:
        if cmd.phase in ("gravity_turn", "coast"):
            # Align with atmosphere-relative velocity so alpha/beta stay near zero.
            from core.dynamics import air_relative_velocity_eci

            v_air = air_relative_velocity_eci(state.position_eci, state.velocity_eci)
            speed = float(np.linalg.norm(v_air))
            if speed > 10.0:
                return v_air / speed
            return local_vertical_eci(state.position_eci, state.time)

        # Build local NED basis in ECI for pitch/yaw command
        r_ecef = eci_to_ecef(state.position_eci, state.time)
        lat, lon, _ = ecef_to_geodetic(r_ecef)
        ned = ned_basis(lat, lon)
        R = earth_rotation_matrix(state.time).T
        north_eci = R @ ned[0]
        east_eci = R @ ned[1]
        return pitch_yaw_to_eci_direction(
            state.position_eci,
            cmd.pitch_rad,
            cmd.yaw_rad,
            east_eci,
            north_eci,
            state.time,
        )


def build_simulator(config_path: Path, output: Path | None = None) -> Simulator:
    vehicle = load_vehicle(config_path)
    with open(config_path, encoding="utf-8") as f:
        mission_cfg = yaml.safe_load(f) or {}
    launch = mission_cfg.get("launch", {})
    guidance = load_mission(config_path, burn_time_s=vehicle.propulsion.burn_time_s)
    config = load_sim_config(config_path)
    if output is not None:
        config.output_csv = output
    return Simulator(vehicle=vehicle, guidance=guidance, config=config, launch=launch)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="TrajectoryLab 6DOF rocket simulator")
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("configs/suborbital_hop.yaml"),
        help="Simulation config YAML (vehicle + mission + launch + simulation)",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output CSV path (overrides config simulation.output_csv)",
    )
    args = parser.parse_args(argv)
    sim = build_simulator(args.config, args.output)
    sim.run()


if __name__ == "__main__":
    main()
