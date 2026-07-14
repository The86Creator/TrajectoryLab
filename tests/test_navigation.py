"""Tests for navigation and guidance."""

from pathlib import Path

import numpy as np

from core.environment import geodetic_to_ecef
from core.navigation import Autopilot, GuidanceCommand
from core.state import State, quaternion_from_two_vectors
from models.guidance.pitch_kickover import PitchKickoverGuidance
from models.guidance.suborbital_hop import load_mission


ROOT = Path(__file__).resolve().parents[1]


def _pad_state(mass: float = 200.0) -> State:
    r = geodetic_to_ecef(0.0, 0.0, 0.0)
    q = quaternion_from_two_vectors(np.array([0.0, 0.0, 1.0]), r / np.linalg.norm(r))
    return State(
        position_eci=r,
        velocity_eci=np.zeros(3),
        quaternion=q,
        angular_velocity_body=np.zeros(3),
        mass=mass,
        time=0.0,
    )


def test_mission_phase_transitions():
    g = load_mission(ROOT / "configs" / "suborbital_hop.yaml", burn_time_s=45.0)
    s = _pad_state()
    assert g.compute(s, 0.0).phase == "vertical"
    assert g.compute(s, 4.0).phase == "roll"
    assert g.compute(s, 7.0).phase == "kickover"
    assert g.compute(s, 15.0).phase == "gravity_turn"
    assert g.compute(s, 80.0).phase == "coast"


def test_kickover_smooth_pitch():
    kick = PitchKickoverGuidance(t_start=0.0, duration=4.0, pitch_end_rad=np.radians(45))
    s = _pad_state()
    p0 = kick.compute(s, 0.0).pitch_rad
    p1 = kick.compute(s, 2.0).pitch_rad
    p2 = kick.compute(s, 4.0).pitch_rad
    assert p0 > p1 > p2
    assert np.isclose(p2, np.radians(45), atol=1e-6)


def test_autopilot_returns_finite_moments():
    ap = Autopilot()
    s = _pad_state()
    cmd = GuidanceCommand(pitch_rad=np.pi / 2, yaw_rad=np.pi / 2, roll_rad=0.0)
    des = s.position_eci / np.linalg.norm(s.position_eci)
    I = np.diag([80.0, 80.0, 2.0])
    act = ap.update(s, cmd, des, 0.01, I)
    assert np.all(np.isfinite(act.control_moment_body))
    assert act.control_moment_body.shape == (3,)


def test_autopilot_commands_moment_for_attitude_error():
    ap = Autopilot()
    s = _pad_state()
    # Desired direction offset from current body +z
    des = np.array([0.2, 0.0, 1.0])
    des = des / np.linalg.norm(des)
    des_eci = __import__("core.state", fromlist=["rotate_body_to_eci"]).rotate_body_to_eci(
        s.quaternion, des
    )
    cmd = GuidanceCommand(pitch_rad=np.pi / 2, yaw_rad=0.0, roll_rad=0.0)
    I = np.diag([80.0, 80.0, 2.0])
    act = ap.update(s, cmd, des_eci, 0.01, I)
    assert np.linalg.norm(act.control_moment_body) > 0.0

