"""Build the OpenSoT whole-body stack for a robot profile (no ROS).

The hierarchy (both robots):

    priority 1: left + right gripper Cartesian, base velocity (x, y, yaw), q_homing [+ gaze]
    priority 2: postural (non-base joints) + 0.005 * manipulability (left, right)
    constraints: joint limits (arm joints padded), velocity limits,
                 collision avoidance (self + environment), base z/roll/pitch fixed,
                 [no sideways base velocity if the base is not holonomic]

Shared by wbc_node, the tests and benchmark/bench_qp.py, so all three solve the
same problem. To add a task: create it here, put it in the expression below and
expose it in `tasks` so the controller can drive it.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import pyopensot as pysot
from pyopensot.constraints.velocity import JointLimits, VelocityLimits
from pyopensot.pyopensot_collision.constraints.velocity import CollisionAvoidance
from pyopensot.tasks.velocity import Cartesian, Gaze, Manipulability, Postural

from tiago_control_node.robots import RobotProfile
from tiago_control_node.utils import EPS_REGULARISATION, v_index_map


@dataclass
class Gains:
    """Task gains (lambda = proportional gain on the task error)."""

    gripper_left: float = 0.1
    gripper_right: float = 0.1
    postural: float = 0.08
    base: float = 0.1
    gaze: float = 1.0


@dataclass
class WbcStack:
    solver: object
    stack: object
    tasks: dict
    collision: object | None  # CollisionAvoidance, or None if disabled
    collision_pairs: set = field(default_factory=set)
    notes: list = field(default_factory=list)  # human-readable build log


def build_stack(
    model,
    profile: RobotProfile,
    gains: Gains,
    dt: float,
    urdf: str,
    *,
    enable_gaze: bool | None = None,
    backend: str = "qpOASES",
) -> WbcStack:
    """Create tasks, constraints and the iHQP solver for `model` (already at its start q)."""
    fr = profile.frames
    notes = []

    g_left = Cartesian("gripper_left_marker", model, fr.left, fr.arm_task_base)
    g_left.setLambda(gains.gripper_left)
    g_right = Cartesian("gripper_right_marker", model, fr.right, fr.arm_task_base)
    g_right.setLambda(gains.gripper_right)
    base = Cartesian("Cartesian_Base", model, fr.base, fr.world)
    base.rotateToLocal(True)  # velocity references are in the base frame
    base.setLambda(0.0)  # pure velocity tracking (teleop twist)

    postural = Postural(model)
    postural.setLambda(gains.postural)
    q_homing = Postural(model)
    q_homing.setWeight(0.0)  # only active while homing

    manip_left = Manipulability(model, g_left)
    manip_right = Manipulability(model, g_right)

    gaze = None
    if profile.gaze_enabled if enable_gaze is None else enable_gaze:
        try:
            gaze = Gaze("Gaze", model, fr.base, fr.camera)
        except Exception as e:  # noqa: BLE001 - the bindings raise plain exceptions
            notes.append(f"gaze task disabled: {e}")

    # Joint limits: trim a margin off the padded joints. getJointLimits() is
    # velocity-space sized (nv), so index it with v_index_map.
    qmin, qmax = model.getJointLimits()
    qmax_p, qmin_p = np.copy(qmax), np.copy(qmin)
    for name, i in v_index_map(model).items():
        if any(s in name for s in profile.padded_joints) and i < len(qmax):
            rng = qmax[i] - qmin[i]
            qmax_p[i] = qmax[i] - rng * profile.joint_limit_margin
            qmin_p[i] = qmin[i] + rng * profile.joint_limit_margin
    qlims = JointLimits(model, qmax_p, qmin_p)
    dqlims = VelocityLimits(model, model.getVelocityLimits(), dt)
    base_con = Cartesian("Base_Con", model, fr.base, fr.world)
    base_con.setLambda(gains.base)

    col = profile.collision
    collision, pairs = None, set()
    try:
        collision = CollisionAvoidance(model, max_pairs=col.max_pairs, collision_urdf=urdf)
        pairs, source = profile.load_collision_pairs()
        collision.setCollisionList(pairs)
        notes.append(f"{len(pairs)} self-collision pairs from {source}")
        if col.env_links is not None:
            collision.setLinksVsEnvironment(set(col.env_links))
        if col.detection_threshold is not None:
            collision.setDetectionThreshold(col.detection_threshold)
    except Exception as e:  # noqa: BLE001
        if col.required:
            raise
        notes.append(f"collision avoidance disabled: {e}")
        collision = None

    top = g_left + g_right + base % [0, 1, 5] + q_homing
    if gaze is not None:
        top = top + gaze
    stack = (top / (postural[6:] + 0.005 * manip_left + 0.005 * manip_right)) << qlims << dqlims
    if collision is not None:
        stack = stack << collision
    stack = stack << base_con % [2, 3, 4]

    tasks = {
        "left": g_left,
        "right": g_right,
        "postural": postural,
        "base": base,
        "manip_left": manip_left,
        "manip_right": manip_right,
        "q_homing": q_homing,
    }
    if gaze is not None:
        tasks["gaze"] = gaze

    if not profile.holonomic:
        # Differential drive: forbid sideways velocity in the base frame.
        base_nh = Cartesian("Base_NonHolonomic", model, fr.base, fr.world)
        base_nh.rotateToLocal(True)
        base_nh.setLambda(0.0)
        stack = stack << base_nh % [1]
        tasks["base_nonholonomic"] = base_nh

    solver = pysot.iHQP(
        stack,
        eps_regularisation=EPS_REGULARISATION,
        be_solver=getattr(pysot.solver_back_ends, backend),
    )
    return WbcStack(solver, stack, tasks, collision, pairs, notes)
