"""Shared fixtures: a real controller (OpenSoT + the robot's capsule URDF), no ROS.

Skips cleanly when pyopensot or the robot description package is not available,
so `test_import.py` / `test_homing.py` still run in a minimal environment.
"""

import numpy as np
import pytest


class FakeClock:
    """Manually advanced clock, so homing timing is deterministic."""

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def home_q(model, profile):
    from tiago_control_node.utils import home_joint_map, load_home_poses, q_index_map

    home = home_joint_map(load_home_poses(profile.name)[profile.home])
    q = np.zeros(model.getJointPosition().size)
    q[3:7] = [0.0, 0.0, 0.0, 1.0]
    for name, i in q_index_map(model).items():
        if "wheel" in name:
            q[i], q[i + 1] = 1.0, 0.0
        elif name in home:
            q[i] = home[name]
    return q


@pytest.fixture
def make_controller():
    """make_controller(robot) -> (controller, clock); clock.t is advanced by tick()."""
    pytest.importorskip("pyopensot")
    xbi = pytest.importorskip("opensot_model_interface.pyxbot2_interface")
    from tiago_control_node.robots import load_profile
    from tiago_control_node.wbc_controller import WbcController
    from tiago_control_node.wbc_stack import Gains, build_stack

    def make(robot, dt=0.01, gains=None):
        profile = load_profile(robot)
        try:
            urdf = profile.load_urdf()
        except Exception as e:  # noqa: BLE001 - description package not built here
            pytest.skip(f"{profile.config_package} not available: {e}")
        model = xbi.ModelInterface2(urdf)
        q0 = home_q(model, profile)
        model.setJointPosition(q0)
        model.update()
        gains = gains or Gains(gaze=profile.gaze_lambda)
        clock = FakeClock()
        wbc = build_stack(model, profile, gains, dt, urdf)
        return WbcController(model, wbc, profile, gains, dt, q0, clock=clock), clock

    return make


def tick(ctrl, clock, n):
    """Run n control ticks, advancing the fake clock by dt each time."""
    results = []
    for _ in range(n):
        results.append(ctrl.step())
        clock.t += ctrl.dt
    return results
