#!/usr/bin/env python3
"""ros_control_bridge: whole-body controller output -> the robot's ros2_control controllers.

Runs ON THE ROBOT, next to its controllers (deploy/deploy_robot.sh copies this
single file; it only needs rclpy + standard ROS messages, nothing else from this
repo). It can also run off-board: `ros2 run tiago_control_node ros_control_bridge`.

    /opensot/joint_states          -> /{arm_left,arm_right,head,torso}_controller/joint_trajectory
    /opensot/base_velocity_command -> the mobile base controller (topic + type auto-detected)

Safety:
  * starts with sending OFF: enable via the `ros_control_bridge/send_commands`
    service (or the restart topic) after checking that the solver's ghost matches
    the robot in RViz;
  * jump guard: on every (re-)enable, refuses to forward while any commanded joint is
    more than `max_jump` rad from /joint_states;
  * restart re-syncs: holds the real pose, asks the solver to reset
    (/streamdeck/reset_config) and resumes only after `<ns>/opensot/reset_complete`;
  * wrist F/T over the limits, `ros_control_bridge/emergency` -> stop: sending off,
    motion controllers deactivated, zero base twist;
  * base twist zeroed if the solver stops sending base commands for `base_cmd_timeout`.
"""

import sys

import rclpy
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import Twist, TwistStamped, WrenchStamped
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = [f"_{i}_joint" for i in range(1, 8)]
JOINT_GROUPS = {  # controller -> joints it owns (same on TIAGo Pro and TIAGo++)
    "head_controller": ["head_1_joint", "head_2_joint"],
    "arm_left_controller": [f"arm_left{s}" for s in ARM],
    "arm_right_controller": [f"arm_right{s}" for s in ARM],
    "torso_controller": ["torso_lift_joint"],
}
BASE_CONTROLLER = "mobile_base_controller"
# PAL Alum (Humble): plain Twist on cmd_vel_unstamped; Cadmium and later: TwistStamped on cmd_vel.
BASE_TOPIC_CANDIDATES = (
    "/mobile_base_controller/cmd_vel_unstamped",
    "/mobile_base_controller/cmd_vel",
)
TWIST_TYPES = {"geometry_msgs/msg/Twist": Twist, "geometry_msgs/msg/TwistStamped": TwistStamped}
DEFAULT_NAMESPACE = {"pro": "tiago_pro", "dual": "tiago"}


# --- pure logic (unit-tested without ROS graph timing) -------------------------------
def max_joint_jump(command: JointState, real: JointState, joints) -> tuple:
    """(largest |command - real| over `joints`, joint name). Joints missing on either side are skipped."""
    real_pos = dict(zip(real.name, real.position, strict=False))
    worst, worst_name = 0.0, None
    for name, pos in zip(command.name, command.position, strict=False):
        if name in joints and name in real_pos:
            d = abs(pos - real_pos[name])
            if d > worst:
                worst, worst_name = d, name
    return worst, worst_name


def pick_base_topic(subscriptions_by_topic: dict):
    """(topic, type name) of the first candidate the base controller subscribes to, or (None, None).

    `subscriptions_by_topic`: topic -> list of message type names of its subscribers.
    """
    for topic in BASE_TOPIC_CANDIDATES:
        for type_name in subscriptions_by_topic.get(topic, []):
            if type_name in TWIST_TYPES:
                return topic, type_name
    return None, None


def fill_trajectory(
    msg: JointTrajectory, data: JointState, time_from_start: float, send_velocity: bool
):
    index = {n: i for i, n in enumerate(data.name)}
    point = msg.points[0]
    for k, joint in enumerate(msg.joint_names):
        i = index.get(joint)
        if i is None:
            continue
        point.positions[k] = data.position[i]
        if send_velocity and len(data.velocity) > i:
            point.velocities[k] = data.velocity[i]
    point.time_from_start = Duration(seconds=time_from_start).to_msg()
    msg.header.stamp = rclpy.time.Time().to_msg()  # zero stamp: start now
    return msg


class RosControlBridge(Node):
    def __init__(self):
        super().__init__("ros_control_bridge_node")

        self.declare_parameters(
            namespace="",
            parameters=[
                ("robot_model", "pro"),
                ("send_commands", False),
                ("time_from_start", 0.0),
                ("send_velocity", False),
                ("wrist_force_limit", 71.0),
                ("wrist_torque_limit", 12.0),
                ("ft_topics", ["wrist_left_ft/corrected", "wrist_right_ft/corrected"]),
                ("base_cmd_topic", "auto"),  # or an explicit topic
                (
                    "base_cmd_type",
                    "auto",
                ),  # or geometry_msgs/msg/Twist | geometry_msgs/msg/TwistStamped
                ("base_cmd_timeout", 0.1),  # s without solver base commands -> zero twist
                ("max_jump", 0.3),  # rad, jump guard
                ("wbc_namespace", ""),  # default from robot_model
                ("reset_timeout", 5.0),  # s to wait for the solver's reset_complete on restart
            ],
        )
        p = self.get_parameter
        self.robot_model = p("robot_model").value
        self.time_from_start = p("time_from_start").value
        self.send_velocity = p("send_velocity").value
        self.force_limit = p("wrist_force_limit").value
        self.torque_limit = p("wrist_torque_limit").value
        self.base_cmd_timeout = p("base_cmd_timeout").value
        self.max_jump = p("max_jump").value
        self.reset_timeout = p("reset_timeout").value
        ns = p("wbc_namespace").value or DEFAULT_NAMESPACE.get(self.robot_model, "")

        self.real_state = None  # last /joint_states
        self.sending = False
        self.armed = False  # jump guard passed since sending was enabled
        self.base_moving = False
        self.last_base_cmd = None  # rclpy Time of the last solver base command
        self.reset_deadline = None  # waiting for the solver's reset_complete until this time
        self.base_pub, self.base_type = None, None

        self.traj_pubs = {
            c: self.create_publisher(JointTrajectory, f"/{c}/joint_trajectory", 1)
            for c in JOINT_GROUPS
        }
        self.traj_msgs = {}
        for c, joints in JOINT_GROUPS.items():
            m = JointTrajectory()
            m.joint_names = list(joints)
            pt = JointTrajectoryPoint()
            pt.positions = [0.0] * len(joints)
            pt.velocities = [0.0] * len(joints)
            m.points.append(pt)
            self.traj_msgs[c] = m
        self.commanded = {j for joints in JOINT_GROUPS.values() for j in joints}

        self.switch_client = self.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )
        self.managed_controllers = [*JOINT_GROUPS, BASE_CONTROLLER]
        self.reset_pub = self.create_publisher(Bool, "/streamdeck/reset_config", 1)

        self.create_subscription(JointState, "/opensot/joint_states", self._wbc_joints_cb, 10)
        self.create_subscription(Twist, "/opensot/base_velocity_command", self._wbc_base_cb, 10)
        self.create_subscription(JointState, "/joint_states", self._real_state_cb, 10)
        self.create_subscription(
            Bool,
            f"/{ns}/opensot/reset_complete" if ns else "opensot/reset_complete",
            self._reset_complete_cb,
            1,
        )
        self.create_service(SetBool, "ros_control_bridge/send_commands", self._send_commands_srv)
        self.create_subscription(
            Float32, "ros_control_bridge/time_from_start", self._time_from_start_cb, 10
        )
        self.create_subscription(
            Bool, "/streamdeck/ros_control_bridge_initiator", self._initiator_cb, 10
        )
        self.create_subscription(Bool, "ros_control_bridge/emergency", self._emergency_cb, 10)
        self.create_subscription(Bool, "ros_control_bridge/restart", self._restart_cb, 10)
        for topic in p("ft_topics").value:
            self.create_subscription(WrenchStamped, topic, lambda m, t=topic: self._ft_cb(m, t), 10)

        self._explicit_base = p("base_cmd_topic").value, p("base_cmd_type").value
        self._resolve_base_publisher()
        self.create_timer(0.02, self._watchdog)
        self.create_timer(2.0, self._resolve_base_publisher)

        if p("send_commands").value:
            self._set_sending(True, "send_commands parameter")
        self.get_logger().info(
            f"Bridge up ({self.robot_model}); sending is {'ON' if self.sending else 'OFF'}: "
            "enable with `ros2 service call /ros_control_bridge/send_commands std_srvs/srv/SetBool '{data: true}'`"
        )

    # --- base command output ------------------------------------------------------------
    def _resolve_base_publisher(self):
        if self.base_pub is not None:
            return
        topic, type_name = self._explicit_base
        if topic == "auto":
            subs = {
                t: [i.topic_type for i in self.get_subscriptions_info_by_topic(t)]
                for t in BASE_TOPIC_CANDIDATES
            }
            topic, type_name = pick_base_topic(subs)
            if topic is None:
                self.get_logger().warn(
                    "No base controller subscriber on "
                    f"{' / '.join(BASE_TOPIC_CANDIDATES)} yet; base commands are dropped until one appears.",
                    throttle_duration_sec=10.0,
                )
                return
        elif type_name == "auto":
            type_name = (
                "geometry_msgs/msg/Twist"
                if topic.endswith("_unstamped")
                else "geometry_msgs/msg/TwistStamped"
            )
        self.base_type = TWIST_TYPES[type_name]
        self.base_pub = self.create_publisher(self.base_type, topic, 1)
        self.get_logger().info(f"Base commands -> {topic} [{type_name}]")

    def _send_base(self, linear_x=0.0, linear_y=0.0, angular_z=0.0):
        if self.base_pub is None:
            return
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = linear_x, linear_y, angular_z
        if self.base_type is TwistStamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist = twist
        else:
            msg = twist
        self.base_pub.publish(msg)
        self.base_moving = any(abs(v) > 1e-9 for v in (linear_x, linear_y, angular_z))

    def _stop_base(self):
        if self.base_moving:
            self._send_base()

    # --- sending state -------------------------------------------------------------------
    def _set_sending(self, on: bool, why: str):
        if on and not self.sending:
            self.armed = False  # jump guard runs again
        if not on:
            self._stop_base()
        if on != self.sending:
            self.get_logger().info(f"Sending {'ON' if on else 'OFF'} ({why})")
        self.sending = on

    # --- callbacks ---------------------------------------------------------------------------
    def _real_state_cb(self, msg: JointState):
        self.real_state = msg

    def _wbc_joints_cb(self, data: JointState):
        if not self.sending or self.reset_deadline is not None:
            return
        if not self.armed:
            if self.real_state is None:
                self.get_logger().warn(
                    "No /joint_states yet: not forwarding.", throttle_duration_sec=2.0
                )
                return
            jump, joint = max_joint_jump(data, self.real_state, self.commanded)
            if jump > self.max_jump:
                self.get_logger().error(
                    f"Jump guard: {joint} would move {jump:.2f} rad (> max_jump {self.max_jump}). "
                    "Not forwarding: reset the solver (restart topic or /streamdeck/reset_config).",
                    throttle_duration_sec=2.0,
                )
                return
            self.armed = True
            self.get_logger().info(
                f"Jump guard passed (max {jump:.3f} rad); forwarding solver commands."
            )
        for c, msg in self.traj_msgs.items():
            self.traj_pubs[c].publish(
                fill_trajectory(msg, data, self.time_from_start, self.send_velocity)
            )

    def _wbc_base_cb(self, msg: Twist):
        self.last_base_cmd = self.get_clock().now()
        if self.sending and self.armed and self.reset_deadline is None:
            self._send_base(msg.linear.x, msg.linear.y, msg.angular.z)

    def _watchdog(self):
        now = self.get_clock().now()
        if self.base_moving and self.last_base_cmd is not None:
            if (now - self.last_base_cmd).nanoseconds * 1e-9 > self.base_cmd_timeout:
                self.get_logger().warn("No base command from the solver: stopping the base.")
                self._stop_base()
        if self.reset_deadline is not None and now > self.reset_deadline:
            self.reset_deadline = None
            self._set_sending(False, "solver did not confirm the reset")
            self.get_logger().error(
                "Restart aborted: no reset_complete from the solver. Sending stays OFF."
            )

    def _reset_complete_cb(self, msg: Bool):
        if msg.data and self.reset_deadline is not None:
            self.reset_deadline = None
            self._set_sending(True, "solver re-synced after restart")

    def _ft_cb(self, msg: WrenchStamped, topic: str):
        f, t = msg.wrench.force, msg.wrench.torque
        if (
            max(abs(f.x), abs(f.y), abs(f.z)) > self.force_limit
            or max(abs(t.x), abs(t.y), abs(t.z)) > self.torque_limit
        ):
            if self.sending:
                self.get_logger().warn(f"{topic} over the F/T limits: EMERGENCY STOP.")
                self._emergency()

    def _emergency(self):
        self._set_sending(False, "emergency")
        self._send_base()  # zero, unconditionally
        self._switch(activate=[], deactivate=self.managed_controllers)

    def _emergency_cb(self, msg: Bool):
        if msg.data:
            self.get_logger().warn("Emergency signal: stopping controllers.")
            self._emergency()

    def _restart_cb(self, msg: Bool):
        if not msg.data:
            return
        self.get_logger().info(
            "Restart: activating controllers, holding the real pose, resetting the solver."
        )
        self._switch(activate=self.managed_controllers, deactivate=[])
        self._hold_real_pose()
        self.sending, self.armed = False, False
        self.reset_deadline = self.get_clock().now() + Duration(seconds=self.reset_timeout)
        self.reset_pub.publish(
            Bool(data=True)
        )  # solver re-syncs to /joint_states, then reset_complete

    def _hold_real_pose(self):
        if self.real_state is None:
            return
        for c, msg in self.traj_msgs.items():
            self.traj_pubs[c].publish(
                fill_trajectory(msg, self.real_state, max(self.time_from_start, 0.5), False)
            )
        self._send_base()

    def _switch(self, activate, deactivate):
        if not self.switch_client.service_is_ready():
            self.get_logger().warn("/controller_manager/switch_controller not available.")
            return
        req = SwitchController.Request()
        req.activate_controllers = list(activate)
        req.deactivate_controllers = list(deactivate)
        req.strictness = SwitchController.Request.BEST_EFFORT
        self.switch_client.call_async(req)

    def _send_commands_srv(self, request, response):
        self._set_sending(bool(request.data), "service")
        response.success = True
        response.message = f"send_commands: {self.sending}"
        return response

    def _time_from_start_cb(self, msg: Float32):
        if msg.data >= 0.0:
            self.time_from_start = msg.data

    def _initiator_cb(self, msg: Bool):
        # Normal shutdown request: stop forwarding and zero the base, but leave the
        # controllers active (deactivating them is reserved for emergencies).
        if not msg.data:
            self._set_sending(False, "initiator shutdown")
            self._send_base()
            raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    node = RosControlBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            node._stop_base()
        except Exception:  # noqa: BLE001 - context may be shut down already
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(args=sys.argv)
