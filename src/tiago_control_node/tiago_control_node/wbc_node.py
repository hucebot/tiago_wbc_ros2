#!/usr/bin/env python3
"""Whole-body controller node for any robot in config/robots.yaml.

ROS I/O only: it turns topics into WbcController calls and publishes the
result. The robot comes from the profile (`tiago_pro_opensot_node` -> pro,
`tiago_opensot_node` -> dual, `wbc_node` -> $ROBOT_MODEL or pro); tunables come
from params.yaml under the profile's node name.

Interface (relative names follow the launch namespace; absolute ones are the
contract with the robot bridge / the global robot_state_publisher):
  sub  cartesian_interface/{left,right}/target_pose  PoseStamped (arm_task_base frame)
  sub  cartesian_interface/base/target_twist         Twist
  sub  opensot/{pause,gaze_lock,home_cmd,external_collisions}, /streamdeck/reset_config
  pub  /opensot/joint_states, /opensot/base_velocity_command,
       opensot/{home_done,reset_complete,viz/*}, /tf (opensot/world -> opensot/base_footprint)
  srv  opensot/enable_external_obstacle               SetBool
"""

from __future__ import annotations

import array
import copy
import os
import time

import numpy as np
import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, Twist
from opensot_model_interface import pyxbot2_interface as xbi
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from tiago_control_node.obstacles import ObstacleSet
from tiago_control_node.robots import RobotProfile, load_profile
from tiago_control_node.utils import home_joint_map, load_home_poses, q_index_map
from tiago_control_node.wbc_controller import WbcController
from tiago_control_node.wbc_stack import Gains, build_stack


class WbcNode(Node):
    def __init__(self, profile: RobotProfile):
        super().__init__(profile.node_name)
        self.profile = profile

        self.declare_parameters(
            namespace="",
            parameters=[
                ("control_dt", 0.01),
                ("lambdas.gripper_right", 0.1),
                ("lambdas.gripper_left", 0.1),
                ("lambdas.postural", 0.08),
                ("lambdas.base", 0.1),
                ("lambdas.gaze", profile.gaze_lambda),
                ("enable_gaze", profile.gaze_enabled),
                # Publish the solved base twist on /opensot/base_velocity_command (the
                # ros_control_bridge forwards it to the mobile base). false = arms only.
                ("publish_base_velocity", True),
            ],
        )
        p = self.get_parameter
        self.dt = p("control_dt").value
        self.gains = Gains(
            gripper_left=p("lambdas.gripper_left").value,
            gripper_right=p("lambdas.gripper_right").value,
            postural=p("lambdas.postural").value,
            base=p("lambdas.base").value,
            gaze=p("lambdas.gaze").value,
        )
        self.enable_gaze = p("enable_gaze").value
        self.publish_base_velocity = p("publish_base_velocity").value
        self._base_moving = False  # a non-zero base command was sent and not yet zeroed

        self.ctrl: WbcController | None = None  # set once the model is built
        self.needs_reset = False
        self.is_paused = False
        self.enable_external_obstacle = False
        self.obstacles = ObstacleSet()

        qos_state = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE, history=QoSHistoryPolicy.KEEP_LAST, depth=1
        )
        self.create_subscription(Bool, "opensot/pause", self._pause_cb, 10)
        self.create_subscription(
            PoseStamped,
            "cartesian_interface/right/target_pose",
            lambda m: self._target_cb("right", m),
            10,
        )
        self.create_subscription(
            PoseStamped,
            "cartesian_interface/left/target_pose",
            lambda m: self._target_cb("left", m),
            10,
        )
        self.create_subscription(Twist, "cartesian_interface/base/target_twist", self._twist_cb, 10)
        self.create_subscription(Bool, "/streamdeck/reset_config", self._reset_cb, 10)
        self.create_subscription(MarkerArray, "opensot/external_collisions", self._obstacles_cb, 10)
        self.create_subscription(Bool, "opensot/gaze_lock", self._gaze_lock_cb, qos_state)
        self.create_subscription(String, "opensot/home_cmd", self._home_cmd_cb, 10)

        self.joint_state_pub = self.create_publisher(JointState, "/opensot/joint_states", 10)
        self.base_vel_pub = self.create_publisher(Twist, "/opensot/base_velocity_command", 10)
        self.reset_ok_pub = self.create_publisher(Bool, "opensot/reset_complete", 1)
        self.home_done_pub = self.create_publisher(Bool, "opensot/home_done", 10)
        self.collision_distances_pub = self.create_publisher(
            Marker, "opensot/viz/collision_distances", 10
        )
        self.active_obstacles_pub = self.create_publisher(
            MarkerArray, "opensot/viz/active_collisions", 10
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_service(SetBool, "opensot/enable_external_obstacle", self._enable_obstacles_srv)

        self.urdf = profile.load_urdf()
        self.home_configs = load_home_poses(profile.name)
        self.get_logger().info(f"{profile.description} whole-body controller initialized.")

    # --- callbacks ------------------------------------------------------------------
    def _target_cb(self, side: str, msg: PoseStamped):
        if self.ctrl is None:
            return
        p, o = msg.pose.position, msg.pose.orientation
        self.ctrl.set_arm_target(
            side, [p.x, p.y, p.z], R.from_quat([o.x, o.y, o.z, o.w]).as_matrix()
        )

    def _twist_cb(self, msg: Twist):
        if self.ctrl is not None:
            self.ctrl.set_base_twist(msg.linear.x, msg.linear.y, msg.angular.z)

    def _home_cmd_cb(self, msg: String):
        if msg.data not in self.home_configs:
            self.get_logger().warn(f"Unknown home config: {msg.data}")
            return
        self.get_logger().info(f"Received native homing command for: {msg.data}")
        if self.ctrl is not None:
            self.ctrl.request_home(home_joint_map(self.home_configs[msg.data]))

    def _gaze_lock_cb(self, msg: Bool):
        if self.ctrl is not None:
            self.ctrl.set_gaze_locked(msg.data)

    def _pause_cb(self, msg: Bool):
        self.is_paused = msg.data

    def _reset_cb(self, msg: Bool):
        if msg.data:
            self.needs_reset = True
            if self.ctrl is not None:
                self.ctrl.clear_arm_targets()
                self.ctrl.set_base_twist(0.0, 0.0, 0.0)

    def _obstacles_cb(self, msg: MarkerArray):
        self.obstacles.update(msg.markers)

    def _enable_obstacles_srv(self, request, response):
        self.enable_external_obstacle = request.data
        response.success = True
        return response

    # --- robot state ------------------------------------------------------------------
    def wait_for_initial_state(self, timeout=4.0):
        """/joint_states merged with the controllers' references, or None after `timeout`."""
        self.get_logger().info(f"Waiting for initial hardware state (timeout: {timeout}s)...")
        base_state = None

        def base_cb(msg):
            nonlocal base_state
            base_state = msg

        subs = [self.create_subscription(JointState, "/joint_states", base_cb, 1)]
        refs = {}
        for ctrl in self.profile.controllers:
            subs.append(
                self.create_subscription(
                    JointTrajectoryControllerState,
                    f"/{ctrl}/controller_state",
                    lambda msg, name=ctrl: refs.update({name: msg}),
                    1,
                )
            )
        t0, ok = time.time(), False
        while rclpy.ok():
            if base_state is not None and len(refs) == len(self.profile.controllers):
                ok = True
                break
            if time.time() - t0 > timeout:
                self.get_logger().warn(
                    "Hardware synchronization timeout! Falling back to home config."
                )
                break
            rclpy.spin_once(self, timeout_sec=0.1)
        for s in subs:
            self.destroy_subscription(s)
        if not ok:
            return None

        out = JointState()
        out.header = base_state.header
        out.name = list(base_state.name)
        out.position = list(base_state.position)
        idx = {n: i for i, n in enumerate(out.name)}
        for state in refs.values():
            if not getattr(state, "reference", None) or not state.reference.positions:
                continue
            for i, name in enumerate(state.joint_names):
                if name in idx:
                    out.position[idx[name]] = state.reference.positions[i]
        return out

    def q_from_state(self, msg, model) -> np.ndarray:
        """Configuration vector from a JointState (missing joints: the profile's home pose)."""
        q = np.zeros(model.getJointPosition().size)
        q[3:7] = [0.0, 0.0, 0.0, 1.0]  # identity floating-base quaternion
        home = home_joint_map(self.home_configs[self.profile.home])
        ros = dict(zip(msg.name, msg.position, strict=False)) if msg else {}
        for name, i in q_index_map(model).items():
            if i >= len(q):
                continue
            if "wheel" in name:
                q[i], q[i + 1] = 1.0, 0.0  # continuous joint: (cos, sin) of 0 rad
            elif name in ros:
                q[i] = ros[name]
            elif name in home:
                q[i] = home[name]
        return q

    # --- outputs ----------------------------------------------------------------------
    def publish_joint_states(self, msg, q, dq, qidx, vidx, wheel_names, tail_start):
        msg.header.stamp = self.get_clock().now().to_msg()
        # Continuous wheel joints are stored as (cos, sin) pairs -> recover the angle.
        for out_i, name in enumerate(wheel_names):
            ci = qidx[name]
            msg.position[out_i] = float(np.arctan2(q[ci + 1], q[ci]))
        msg.position[len(wheel_names) :] = array.array("d", q[tail_start:])
        msg.velocity = array.array("d", [0.0] * len(msg.position))
        # Torso gets a velocity feed-forward (it is slow and benefits from it).
        if "torso_lift_joint" in vidx:
            msg.velocity[len(wheel_names)] = dq[vidx["torso_lift_joint"]] / self.dt
        self.joint_state_pub.publish(msg)

    def publish_base_twist(self, vx: float, vy: float, wz: float):
        """Solved base velocity (base frame) -> /opensot/base_velocity_command."""
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
        self.base_vel_pub.publish(msg)
        self._base_moving = any(abs(v) > 1e-9 for v in (vx, vy, wz))

    def stop_base(self):
        """Send one zero twist if the base was last commanded to move."""
        if self.publish_base_velocity and self._base_moving:
            self.publish_base_twist(0.0, 0.0, 0.0)

    def publish_collision_distances(self, witness_points, stamp):
        m = Marker()
        m.pose.orientation.w = 1.0
        m.type = Marker.LINE_LIST
        m.action = Marker.ADD
        m.header.frame_id = "opensot/world"
        m.header.stamp = stamp
        m.ns = "collision_distances"
        m.id = 0
        m.scale.x = 0.005
        m.color.r, m.color.g, m.color.b, m.color.a = 0.4, 0.6, 0.7, 0.8
        for pa, pb in witness_points:
            m.points.append(Point(x=pa[0], y=pa[1], z=pa[2]))
            m.points.append(Point(x=pb[0], y=pb[1], z=pb[2]))
        self.collision_distances_pub.publish(m)

    def publish_active_obstacles(self, stamp):
        msg = MarkerArray()
        if self.enable_external_obstacle:
            for marker in self.obstacles.active_markers():
                m = copy.deepcopy(marker)
                m.header.stamp = stamp
                m.action = Marker.ADD
                msg.markers.append(m)
        else:
            m = Marker()
            m.action = Marker.DELETEALL
            msg.markers.append(m)
        if msg.markers:
            self.active_obstacles_pub.publish(msg)

    def log_events(self, events):
        for level, text in events:
            if level == "error":
                self.get_logger().error(text, throttle_duration_sec=1.0)
            elif level == "warn":
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)


def run(profile: RobotProfile, args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WbcNode(profile)
        model = xbi.ModelInterface2(node.urdf)
        q = node.q_from_state(node.wait_for_initial_state(), model)
        model.setJointPosition(q)
        model.update()

        wbc = build_stack(
            model, profile, node.gains, node.dt, node.urdf, enable_gaze=node.enable_gaze
        )
        for note in wbc.notes:
            node.get_logger().info(note)
        ctrl = WbcController(model, wbc, profile, node.gains, node.dt, q)
        node.ctrl = ctrl

        qidx, vidx = ctrl.qidx, ctrl.vidx
        wheel_names = [n for n in model.getJointNames() if "wheel" in n]
        tail_start = min(i for n, i in qidx.items() if "wheel" not in n)
        js = JointState()
        js.name = model.getJointNames()[1:]
        js.position = [0.0] * len(js.name)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = "opensot/world", "opensot/base_footprint"

        while rclpy.ok():
            start = time.perf_counter()

            if node.needs_reset:
                node.needs_reset = False
                ctrl.resync(node.q_from_state(node.wait_for_initial_state(), model))
                node.reset_ok_pub.publish(Bool(data=True))

            node.obstacles.sync(wbc.collision, node.enable_external_obstacle)
            res = ctrl.step()
            node.log_events(res.events)
            if res.home_done:
                node.home_done_pub.publish(Bool(data=True))

            if not node.is_paused and not res.halted:
                node.publish_joint_states(js, res.q, res.dq, qidx, vidx, wheel_names, tail_start)
                if node.publish_base_velocity:
                    node.publish_base_twist(*ctrl.base_twist_of(res.dq))
            else:
                node.stop_base()  # paused or solver halted: stop the base once

            stamp = node.get_clock().now().to_msg()
            tf.header.stamp = stamp
            t, r = tf.transform.translation, tf.transform.rotation
            t.x, t.y, t.z = res.q[0:3]
            r.x, r.y, r.z, r.w = res.q[3:7]
            node.tf_broadcaster.sendTransform(tf)

            rclpy.spin_once(node, timeout_sec=0)

            if wbc.collision is not None:
                node.publish_collision_distances(
                    wbc.collision.getOrderedWitnessPointVector(), stamp
                )
            node.publish_active_obstacles(stamp)

            elapsed = time.perf_counter() - start
            if elapsed < node.dt:
                time.sleep(node.dt - elapsed)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.stop_base()  # don't leave the base with a non-zero command
            except Exception:  # noqa: BLE001 - context may already be shut down
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    """Generic entry point: robot from $ROBOT_MODEL (default pro)."""
    run(load_profile(os.environ.get("ROBOT_MODEL", "pro")), args)


def main_pro(args=None):
    run(load_profile("pro"), args)


def main_dual(args=None):
    run(load_profile("dual"), args)


if __name__ == "__main__":
    main()
