#!/usr/bin/env python3
"""End-to-end check through ROS: drive the real tiago_pro_opensot_node with
target poses and measure, from outside the node,

* the control loop period (inter-arrival of /opensot/joint_states),
* tracking: FK of the commanded joints vs the target, per waypoint,
* time-to-converge (|e| < 1 cm) for each step target.

Run inside an image while the node is up (see ros_e2e.sh). Targets are sent in
base_link (the arm tasks' base frame) as offsets from the gripper home poses.
"""

import argparse
import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from opensot_model_interface import pyxbot2_interface as xbi
from rclpy.node import Node
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import JointState
from tiago_control_node.robots import load_profile

WAYPOINTS = [  # (dx, dy_left, dz, yaw_deg); right arm mirrors dy and yaw
    (0.15, 0.00, 0.00, 0),
    (0.15, 0.10, 0.10, 20),
    (0.05, 0.15, -0.10, 0),
    (0.20, -0.05, 0.05, -20),
    (0.10, 0.05, 0.20, 0),
    (0.00, 0.00, 0.00, 0),
]
HOLD_S = 4.0


class Driver(Node):
    def __init__(self, profile, ns):
        super().__init__("e2e_driver")
        self.profile = profile
        self.frames = {"left": profile.frames.left, "right": profile.frames.right}
        self.model = xbi.ModelInterface2(profile.load_urdf())
        self.q = None
        self.stamps = []
        self.pub = {
            s: self.create_publisher(PoseStamped, f"/{ns}/cartesian_interface/{s}/target_pose", 10)
            for s in ("left", "right")
        }
        self.create_subscription(JointState, "/opensot/joint_states", self._js, 50)
        self.twist_pub = self.create_publisher(
            Twist, f"/{ns}/cartesian_interface/base/target_twist", 10
        )
        self.base_cmds = []
        self.create_subscription(
            Twist,
            "/opensot/base_velocity_command",
            lambda m: self.base_cmds.append((m.linear.x, m.linear.y, m.angular.z)),
            50,
        )
        self.names = None

    def _js(self, msg):
        # node-side publish time (pub_to_control_bridge stamps with its clock)
        self.stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        if self.names is None:
            self.names = list(msg.name)
            self.qidx = {}
            idx = 7
            for n in self.model.getJointNames():
                if n == "reference":
                    continue
                self.qidx[n] = idx
                idx += 2 if "wheel" in n else 1
        q = np.zeros(self.model.getJointPosition().size)
        q[6] = 1.0
        for n, p in zip(msg.name, msg.position, strict=False):
            i = self.qidx.get(n)
            if i is None:
                continue
            if "wheel" in n:
                q[i], q[i + 1] = np.cos(p), np.sin(p)
            else:
                q[i] = p
        self.q = q

    def ee(self, side):
        self.model.setJointPosition(self.q)
        self.model.update()
        T = self.model.getPose(self.frames[side], self.profile.frames.arm_task_base)
        return np.array(T.translation), np.array(T.linear)

    def send(self, side, p, Rm):
        m = PoseStamped()
        m.header.frame_id = self.profile.frames.arm_task_base
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
        x, y, z, w = R.from_matrix(Rm).as_quat()
        m.pose.orientation.x, m.pose.orientation.y = float(x), float(y)
        m.pose.orientation.z, m.pose.orientation.w = float(z), float(w)
        self.pub[side].publish(m)


def spin_for(node, sec, cb=None):
    t_end = time.perf_counter() + sec
    while time.perf_counter() < t_end:
        rclpy.spin_once(node, timeout_sec=0.002)
        if cb:
            cb()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", default="pro", help="robot profile (config/robots.yaml)")
    ap.add_argument("--ns", default=None, help="app namespace (default: the profile's)")
    ap.add_argument("--label", default="pip")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    rclpy.init()
    profile = load_profile(a.robot)
    node = Driver(profile, a.ns or profile.namespace)
    t0 = time.perf_counter()
    while node.q is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.perf_counter() - t0 > 60:
            raise SystemExit("no /opensot/joint_states after 60 s -- is the node up?")
    spin_for(node, 2.0)  # settle
    home = {s: node.ee(s) for s in ("left", "right")}
    node.stamps.clear()

    log = {"t": [], "err_l": [], "err_r": [], "wp": []}
    per_wp = []
    t_start = time.perf_counter()
    for k, (dx, dy, dz, yaw) in enumerate(WAYPOINTS):
        tgt = {}
        for s, sgn in (("left", 1), ("right", -1)):
            p0, R0 = home[s]
            tgt[s] = (
                p0 + [dx, sgn * dy, dz],
                R.from_euler("z", sgn * yaw, degrees=True).as_matrix() @ R0,
            )
        t_wp = time.perf_counter()
        conv = {"left": None, "right": None}

        def tick(tgt=tgt, t_wp=t_wp, conv=conv, k=k):
            for s in (
                "left",
                "right",
            ):  # stream at ~100 Hz like the RViz marker / cartesian_interface
                node.send(s, *tgt[s])
            now = time.perf_counter()
            if node.q is None:
                return
            e = {s: float(np.linalg.norm(node.ee(s)[0] - tgt[s][0])) for s in ("left", "right")}
            for s in ("left", "right"):
                if conv[s] is None and e[s] < 0.01:
                    conv[s] = now - t_wp
            log["t"].append(now - t_start)
            log["err_l"].append(e["left"])
            log["err_r"].append(e["right"])
            log["wp"].append(k)

        t_end = t_wp + HOLD_S
        while time.perf_counter() < t_end:
            for _ in range(20):  # drain: spin_once runs at most one callback
                rclpy.spin_once(node, timeout_sec=0.0)
            tick()
            time.sleep(0.01)
        n_wp = sum(1 for w in log["wp"] if w == k)
        per_wp.append(
            dict(
                wp=k,
                converge_s=conv,
                final_err={"left": log["err_l"][-1], "right": log["err_r"][-1]},
                samples=n_wp,
            )
        )

    # --- base twist: command -> /opensot/base_velocity_command (what the bridge forwards) ---
    cmd = (0.2, 0.05, 0.3)
    node.base_cmds.clear()
    t_end = time.perf_counter() + 2.0
    while time.perf_counter() < t_end:
        tw = Twist()
        tw.linear.x, tw.linear.y, tw.angular.z = cmd
        node.twist_pub.publish(tw)
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(0.01)
    steady = (
        np.array(node.base_cmds[len(node.base_cmds) // 2 :]) if node.base_cmds else np.zeros((1, 3))
    )
    node.twist_pub.publish(Twist())
    spin_for(node, 0.5)
    base = dict(
        commanded=cmd,
        echoed_mean=steady.mean(axis=0).round(4).tolist(),
        samples=len(node.base_cmds),
        final=list(node.base_cmds[-1]) if node.base_cmds else None,
    )

    st = np.diff(np.sort(np.array(node.stamps))) * 1e3
    res = dict(
        label=a.label,
        robot=a.robot,
        loop_period_ms=dict(
            n=int(st.size),
            median=float(np.median(st)),
            mean=float(np.mean(st)),
            p01=float(np.percentile(st, 1)),
            p99=float(np.percentile(st, 99)),
            max=float(st.max()),
            rate_hz=float(1e3 / np.mean(st)),
        ),
        waypoints=per_wp,
        base_twist=base,
        log=log,
    )
    json.dump(res, open(a.out, "w"))
    lp = res["loop_period_ms"]
    print(
        f"[{a.label}] loop period median {lp['median']:.2f} ms  p99 {lp['p99']:.2f} ms  "
        f"max {lp['max']:.2f} ms  rate {lp['rate_hz']:.1f} Hz"
    )
    print(
        f"[{a.label}] base twist cmd {base['commanded']} -> echoed {base['echoed_mean']} "
        f"({base['samples']} msgs), after stop {base['final']}"
    )
    for w in per_wp:
        c = w["converge_s"]
        print(
            f"[{a.label}] wp{w['wp']}: converge L={c['left'] if c['left'] is None else round(c['left'], 2)}s "
            f"R={c['right'] if c['right'] is None else round(c['right'], 2)}s  "
            f"final |e| L={w['final_err']['left']*100:.2f}cm R={w['final_err']['right']*100:.2f}cm"
        )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
