"""The whole-body controller on the real robot models (OpenSoT, no ROS)."""

import numpy as np
import pytest
from conftest import tick
from tiago_control_node.robots import available_robots

ROBOTS = available_robots()


def ee_pos(ctrl, side):
    fr = ctrl.profile.frames
    frame = fr.left if side == "left" else fr.right
    return np.asarray(ctrl.model.getPose(frame, fr.arm_task_base).translation)


@pytest.mark.parametrize("robot", ROBOTS)
def test_reach_targets(make_controller, robot):
    """Both grippers reach a target 10 cm away; the QP never fails."""
    ctrl, clock = make_controller(robot)
    start = {s: ee_pos(ctrl, s) for s in ("left", "right")}
    rot = {
        s: np.asarray(
            ctrl.model.getPose(
                getattr(ctrl.profile.frames, s), ctrl.profile.frames.arm_task_base
            ).linear
        )
        for s in ("left", "right")
    }
    goal = {
        "left": start["left"] + [0.10, 0.05, 0.05],
        "right": start["right"] + [0.10, -0.05, 0.05],
    }
    for s in ("left", "right"):
        assert ctrl.set_arm_target(s, goal[s], rot[s])

    results = tick(ctrl, clock, 300)

    assert all(r.solved for r in results)
    assert not any(r.halted for r in results)
    assert np.all(np.isfinite(ctrl.q))
    for s in ("left", "right"):
        assert np.linalg.norm(ee_pos(ctrl, s) - goal[s]) < 0.01, s


@pytest.mark.parametrize("robot", ROBOTS)
def test_hold_does_not_drift(make_controller, robot):
    """Without targets the arms stay where they are."""
    ctrl, clock = make_controller(robot)
    start = {s: ee_pos(ctrl, s) for s in ("left", "right")}
    tick(ctrl, clock, 200)
    for s in ("left", "right"):
        assert np.linalg.norm(ee_pos(ctrl, s) - start[s]) < 1e-3, s


KNOWN_BAD_HOME = pytest.mark.xfail(
    reason="dual 'default' home pose has arm_*_4_joint=2.35 beyond the padded limit 2.287, "
    "so homing ends by timeout (see test_home_poses_inside_padded_limits)",
    strict=True,
)


@pytest.mark.parametrize(
    "robot", [pytest.param(r, marks=KNOWN_BAD_HOME) if r == "dual" else r for r in ROBOTS]
)
def test_homing_returns_home_and_signals_done(make_controller, robot):
    from conftest import home_q

    ctrl, clock = make_controller(robot)
    q_home = home_q(ctrl.model, ctrl.profile)
    # move away first
    start = ee_pos(ctrl, "left")
    rot = np.asarray(
        ctrl.model.getPose(ctrl.profile.frames.left, ctrl.profile.frames.arm_task_base).linear
    )
    ctrl.set_arm_target("left", start + [0.12, 0.0, 0.08], rot)
    tick(ctrl, clock, 150)
    assert np.max(np.abs(ctrl.q - q_home)) > 0.05

    from tiago_control_node.utils import home_joint_map, load_home_poses

    ctrl.request_home(home_joint_map(load_home_poses(robot)[ctrl.profile.home]))
    results = tick(ctrl, clock, 300)
    done = [r for r in results if r.home_done]
    assert len(done) == 1, "homing should finish exactly once"
    assert not ctrl.homing.active
    # converged within tolerance (not the forced completion after the timeout)
    messages = [text for _, text in done[0].events]
    assert any(text.startswith("Homing complete!") for text in messages), messages
    # (after homing the gaze task may turn the head again, so don't compare q at the end)
    # arm targets are refused for 0.5 s after homing, then accepted again
    assert clock.t >= ctrl.settle_until and ctrl.accepting_targets


def test_gaze_lock_zeroes_the_gaze_task(make_controller):
    ctrl, clock = make_controller("pro")
    gaze = ctrl.tasks.get("gaze")
    if gaze is None:
        pytest.skip("gaze task not built")
    n = gaze.getTaskSize()
    ctrl.set_gaze_locked(True)
    tick(ctrl, clock, 1)
    assert np.allclose(gaze.getWeight(), np.zeros((n, n)))
    ctrl.set_gaze_locked(False)
    tick(ctrl, clock, 1)
    assert np.allclose(gaze.getWeight(), np.eye(n))


@pytest.mark.parametrize("robot", ROBOTS)
def test_base_twist_is_tracked(make_controller, robot):
    """The solved base motion (what wbc_node publishes) follows the commanded twist.

    Within 1 %: the large Tikhonov regularisation shrinks it slightly (~0.2 %).
    A non-holonomic base never moves sideways, whatever is commanded.
    """
    ctrl, clock = make_controller(robot)
    ctrl.set_base_twist(0.3, 0.1, 0.4)
    results = tick(ctrl, clock, 50)
    vx, vy, wz = ctrl.base_twist_of(results[-1].dq)
    assert vx == pytest.approx(0.3, rel=0.01)
    assert wz == pytest.approx(0.4, rel=0.01)
    if ctrl.profile.holonomic:
        assert vy == pytest.approx(0.1, rel=0.01)
    else:
        assert abs(vy) < 1e-9

    ctrl.set_base_twist(0.0, 0.0, 0.0)
    results = tick(ctrl, clock, 5)
    assert np.allclose(ctrl.base_twist_of(results[-1].dq), 0.0, atol=1e-9)
