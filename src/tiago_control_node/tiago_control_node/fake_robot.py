#!/usr/bin/env python3
"""A stand-in for the robot's ros2_control side, to test WBC + bridge without hardware.

    /{arm_left,arm_right,head,torso}_controller/joint_trajectory  -> joints jump to the last point
    <base topic> (Twist or TwistStamped)                           -> integrated planar base pose
    /joint_states, /<ctrl>/controller_state                        <- published at 100 / 50 Hz
    /controller_manager/switch_controller                          <- inactive controllers ignore commands
    /fake_robot/base_twist (Twist)                                 <- echo of the last base command

Starts at the profile's home pose, so the solver syncs to it on start-up.
`make sim-robot` / `pixi run sim-robot` run it with the solver and the bridge.
"""

import math

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from tiago_control_node.robots import load_profile
from tiago_control_node.utils import home_joint_map, load_home_poses

ARM = [f"_{i}_joint" for i in range(1, 8)]
JOINT_GROUPS = {
    "head_controller": ["head_1_joint", "head_2_joint"],
    "arm_left_controller": [f"arm_left{s}" for s in ARM],
    "arm_right_controller": [f"arm_right{s}" for s in ARM],
    "torso_controller": ["torso_lift_joint"],
}


class FakeRobot(Node):
    def __init__(self):
        super().__init__("fake_robot")
        self.declare_parameters(
            namespace="",
            parameters=[
                ("robot_model", "pro"),
                ("base_topic", "/mobile_base_controller/cmd_vel_unstamped"),
                ("base_stamped", False),
            ],
        )
        profile = load_profile(self.get_parameter("robot_model").value)
        home = home_joint_map(load_home_poses(profile.name)[profile.home])
        self.positions = {j: home.get(j, 0.0) for joints in JOINT_GROUPS.values() for j in joints}
        self.active = {*JOINT_GROUPS, "mobile_base_controller"}
        self.base = [0.0, 0.0, 0.0]  # x, y, yaw
        self.base_twist = Twist()
        self.base_msgs = 0
        self.trajectories = {c: 0 for c in JOINT_GROUPS}

        for c in JOINT_GROUPS:
            self.create_subscription(
                JointTrajectory, f"/{c}/joint_trajectory", lambda m, c=c: self._traj_cb(c, m), 10
            )
        base_topic = self.get_parameter("base_topic").value
        if self.get_parameter("base_stamped").value:
            self.create_subscription(TwistStamped, base_topic, lambda m: self._base_cb(m.twist), 10)
        else:
            self.create_subscription(Twist, base_topic, self._base_cb, 10)

        self.js_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.state_pubs = {
            c: self.create_publisher(JointTrajectoryControllerState, f"/{c}/controller_state", 10)
            for c in JOINT_GROUPS
        }
        self.echo_pub = self.create_publisher(Twist, "/fake_robot/base_twist", 10)
        self.create_service(
            SwitchController, "/controller_manager/switch_controller", self._switch_srv
        )
        self.create_timer(0.01, self._publish_joint_states)
        self.create_timer(0.02, self._publish_controller_states)
        self.get_logger().info(f"Fake {profile.description}: base commands on {base_topic}")

    def _traj_cb(self, controller, msg: JointTrajectory):
        if controller not in self.active or not msg.points:
            return
        self.trajectories[controller] += 1
        for name, pos in zip(msg.joint_names, msg.points[-1].positions, strict=False):
            if name in self.positions:
                self.positions[name] = pos

    def _base_cb(self, twist: Twist):
        if "mobile_base_controller" not in self.active:
            return
        self.base_msgs += 1
        self.base_twist = twist
        dt, yaw = 0.01, self.base[2]
        self.base[0] += (twist.linear.x * math.cos(yaw) - twist.linear.y * math.sin(yaw)) * dt
        self.base[1] += (twist.linear.x * math.sin(yaw) + twist.linear.y * math.cos(yaw)) * dt
        self.base[2] += twist.angular.z * dt
        self.echo_pub.publish(twist)

    def _publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.positions)
        msg.position = [float(v) for v in self.positions.values()]
        self.js_pub.publish(msg)

    def _publish_controller_states(self):
        for c, joints in JOINT_GROUPS.items():
            msg = JointTrajectoryControllerState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.joint_names = list(joints)
            point = JointTrajectoryPoint()
            point.positions = [float(self.positions[j]) for j in joints]
            msg.reference = point
            msg.feedback = point
            self.state_pubs[c].publish(msg)

    def _switch_srv(self, request, response):
        self.active -= set(request.deactivate_controllers)
        self.active |= set(request.activate_controllers)
        self.get_logger().info(f"switch_controller: active = {sorted(self.active)}")
        response.ok = True
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FakeRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
