"""One control tick of the whole-body controller, without ROS.

`WbcController` owns the solver state (q) and turns the current inputs -- arm
targets, base twist, gaze lock, homing requests -- into task references, solves
the QP and integrates. `wbc_node` only translates ROS messages to these calls
and publishes the result, so this file can be unit-tested and benchmarked.

    ctrl = WbcController(model, build_stack(...), profile, gains, dt, q0)
    ctrl.set_arm_target("left", position, rotation)   # in profile.frames.arm_task_base
    ctrl.set_base_twist(vx, vy, wz)                   # base frame, m/s and rad/s
    result = ctrl.step()                              # -> q, dq, base twist, events
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np

from tiago_control_node.homing import HomingInterpolator
from tiago_control_node.robots import RobotProfile
from tiago_control_node.utils import q_index_map, v_index_map
from tiago_control_node.wbc_stack import Gains, WbcStack

SIDES = ("right", "left")  # same processing order as the original nodes


@dataclass
class StepResult:
    q: np.ndarray
    dq: np.ndarray
    solved: bool  # this tick's QP succeeded
    halted: bool  # too many consecutive failures: don't send commands
    home_done: bool = False  # a homing finished on this tick
    events: list = field(default_factory=list)  # (level, message) for the caller to log


class WbcController:
    SOLVER_FAIL_LIMIT = 20  # consecutive failures before commands are held back

    def __init__(
        self,
        model,
        wbc: WbcStack,
        profile: RobotProfile,
        gains: Gains,
        dt: float,
        q0,
        *,
        homing: HomingInterpolator | None = None,
        clock=time.perf_counter,
    ):
        self.model = model
        self.wbc = wbc
        self.tasks = wbc.tasks
        self.profile = profile
        self.gains = gains
        self.dt = dt
        self.q = np.array(q0, dtype=float)
        self.qidx = q_index_map(model)
        self.vidx = v_index_map(model)
        self._clock = clock
        self.homing = homing or HomingInterpolator(
            duration=0.5, settle=2.0, tol=0.05, time_fn=clock
        )

        self.targets = {"left": None, "right": None}  # (position[3], rotation[3x3]) or None
        self.base_twist = np.zeros(3)  # vx, vy, wz in the base frame
        self.gaze_locked = profile.gaze_locked_at_start
        self.settle_until = 0.0  # arm targets are ignored until this time (after homing)
        self.fail_streak = 0
        self._frames = {
            "left": (profile.frames.left, "left"),
            "right": (profile.frames.right, "right"),
        }

    # --- inputs -------------------------------------------------------------------
    @property
    def accepting_targets(self) -> bool:
        return self._clock() >= self.settle_until

    def set_arm_target(self, side: str, position, rotation) -> bool:
        """Track `position` / `rotation` (arm_task_base frame). Ignored while homing settles."""
        if not self.accepting_targets:
            return False
        self.targets[side] = (np.asarray(position, dtype=float), np.asarray(rotation, dtype=float))
        return True

    def clear_arm_targets(self) -> None:
        self.targets = {"left": None, "right": None}

    def set_base_twist(self, vx: float, vy: float, wz: float) -> None:
        self.base_twist = np.array([vx, vy, wz], dtype=float)

    def set_gaze_locked(self, locked: bool) -> None:
        self.gaze_locked = bool(locked)

    def request_home(self, joint_targets: dict) -> None:
        self.homing.request(joint_targets)

    def resync(self, q) -> None:
        """Restart from a measured configuration (e.g. after a reset)."""
        self.clear_arm_targets()
        self.base_twist = np.zeros(3)
        self.q = np.array(q, dtype=float)
        self.model.setJointPosition(self.q)
        self.model.update()
        for t in self.tasks.values():
            if hasattr(t, "reset"):
                t.reset()

    # --- helpers --------------------------------------------------------------------
    def base_twist_of(self, dq) -> tuple:
        """(vx, vy, wz) of the solved base motion, base frame (floating-base dq is local)."""
        return dq[0] / self.dt, dq[1] / self.dt, dq[5] / self.dt

    def _set_cartesian_ref(self, task, position, rotation) -> None:
        ref = task.getReference()[0]
        ref.translation = position
        ref.linear = rotation
        task.setReference(ref, np.zeros(6))

    def _hold(self, task, frame) -> None:
        """Pin a Cartesian reference to the frame's current pose (reset() drifts)."""
        cur = self.model.getPose(frame, self.profile.frames.arm_task_base)
        self._set_cartesian_ref(task, cur.translation, cur.linear)

    # --- the tick -------------------------------------------------------------------
    def step(self) -> StepResult:
        model, tasks, fr = self.model, self.tasks, self.profile.frames
        events, home_done = [], False
        q = self.q

        model.setJointPosition(q)
        model.update()

        gaze = tasks.get("gaze")
        if gaze is not None and not self.homing.active:
            gaze.setGaze(model.getPose(fr.right, fr.base))  # look at the right gripper

        if self.homing.active:
            # Steer q_homing, postural AND both arm Cartesian references to the same
            # interpolated config every tick: every task pulls the same way, so there is
            # no priority fight and no hand-off when the interpolation ends.
            if not self.homing.started:
                self.homing.start(q, self.qidx)
                events.append(("info", "Starting native OpenSoT homing..."))
                self.base_twist = np.zeros(3)
                tasks["q_homing"].setWeight(0.5)
                tasks["q_homing"].setLambda(0.1)
                tasks["postural"].setLambda(0.1)
                if gaze is not None:
                    gaze.setLambda(0.0)

            # Reject stale arm targets during homing and for 0.5 s after.
            self.settle_until = self._clock() + 0.5
            self.clear_arm_targets()

            s, q_ref = self.homing.q_ref()
            tasks["q_homing"].setReference(q_ref)
            tasks["postural"].setReference(q_ref)

            # Move the arm Cartesian references onto the FK of the interpolated config.
            model.setJointPosition(q_ref)
            model.update()
            for side in ("left", "right"):
                ee = model.getPose(self._frames[side][0], fr.arm_task_base)
                self._set_cartesian_ref(tasks[side], ee.translation, ee.linear)
            model.setJointPosition(q)
            model.update()

            q_err = self.homing.rms_error(q, self.qidx)
            if self.homing.should_finish(s, q_err):
                if q_err < self.homing.tol:
                    events.append(("info", f"Homing complete! (Final error: {q_err:.3f})"))
                else:
                    events.append(
                        (
                            "warn",
                            f"Homing timed out! Forcing completion. (Final error: {q_err:.3f})",
                        )
                    )
                self.homing.finish()
                tasks["q_homing"].setWeight(0.0)
                self.clear_arm_targets()
                home_done = True
        else:
            for side in SIDES:
                target = self.targets[side]
                if target is not None:
                    self._set_cartesian_ref(tasks[side], target[0], target[1])
                else:
                    self._hold(tasks[side], self._frames[side][0])

        if gaze is not None and not self.homing.active:
            n = gaze.getTaskSize()
            if self.gaze_locked:
                gaze.setLambda(0.0)
                gaze.setWeight(np.zeros((n, n)))
            else:
                gaze.setLambda(self.gains.gaze)
                gaze.setWeight(np.eye(n))

        vx, vy, wz = self.base_twist * self.dt
        tasks["base"].setVelocityLocalReference(np.array([vx, vy, 0, 0, 0, wz]).reshape(6, 1))

        self.wbc.stack.update()

        dq = np.zeros(model.getNv())
        solved = True
        try:
            dq = self.wbc.solver.solve()
            if self.fail_streak >= self.SOLVER_FAIL_LIMIT:
                events.append(("warn", "Solver recovered; resuming joint commands."))
            self.fail_streak = 0
        except Exception as e:  # noqa: BLE001 - the bindings raise plain exceptions
            solved = False
            self.fail_streak += 1
            events.append(("error", f"Solver fail: {e}"))

        self.q = model.sum(q, dq)

        halted = self.fail_streak >= self.SOLVER_FAIL_LIMIT
        if halted and self.fail_streak == self.SOLVER_FAIL_LIMIT:
            events.append(
                (
                    "error",
                    f"Solver failed {self.SOLVER_FAIL_LIMIT}x in a row -- holding position, "
                    "not publishing joint commands until it recovers.",
                )
            )
        return StepResult(self.q, dq, solved, halted, home_done, events)
