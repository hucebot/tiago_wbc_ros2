"""ros_control_bridge: the pure logic, and the safety behaviour against the fake robot.

The integration tests run the real bridge + fake_robot in-process on a private DDS
domain (no hardware, nothing leaves the PC).
"""

import os
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import Twist  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402
from tiago_control_node import ros_control_bridge as rcb  # noqa: E402


def js(names, positions):
    m = JointState()
    m.name, m.position = list(names), [float(p) for p in positions]
    return m


# --- pure logic -------------------------------------------------------------------------
def test_max_joint_jump_only_compares_commanded_joints_present_on_both_sides():
    cmd = js(["a", "b", "wheel"], [1.0, 0.0, 5.0])
    real = js(["a", "b", "c"], [0.9, 0.5, 0.0])
    assert rcb.max_joint_jump(cmd, real, {"a", "b"}) == pytest.approx((0.5, "b"))
    assert rcb.max_joint_jump(cmd, real, {"a"}) == pytest.approx((0.1, "a"))
    assert rcb.max_joint_jump(cmd, real, {"wheel"}) == (0.0, None)


def test_pick_base_topic_prefers_unstamped_then_stamped():
    unstamped, stamped = rcb.BASE_TOPIC_CANDIDATES
    assert rcb.pick_base_topic({}) == (None, None)
    assert rcb.pick_base_topic({stamped: ["geometry_msgs/msg/TwistStamped"]}) == (
        stamped,
        "geometry_msgs/msg/TwistStamped",
    )
    both = {unstamped: ["geometry_msgs/msg/Twist"], stamped: ["geometry_msgs/msg/TwistStamped"]}
    assert rcb.pick_base_topic(both) == (unstamped, "geometry_msgs/msg/Twist")
    assert rcb.pick_base_topic({unstamped: ["std_msgs/msg/String"]}) == (None, None)


# --- against the fake robot ---------------------------------------------------------------
@pytest.fixture(params=["unstamped"])
def graph(request):
    """bridge + fake robot + a test node, spun together on a private domain."""
    pytest.importorskip("controller_manager_msgs")
    from rclpy.executors import SingleThreadedExecutor
    from tiago_control_node.fake_robot import FakeRobot

    os.environ["ROS_DOMAIN_ID"] = str(90 + os.getpid() % 30)
    ctx = rclpy.Context()
    rclpy.init(context=ctx)

    from rclpy.parameter import Parameter

    overrides = []
    if request.param == "stamped":  # PAL Cadmium+: TwistStamped on cmd_vel
        overrides = [
            Parameter("base_topic", value="/mobile_base_controller/cmd_vel"),
            Parameter("base_stamped", value=True),
        ]
    robot = _with_context(FakeRobot, ctx, overrides)
    bridge = _with_context(rcb.RosControlBridge, ctx)
    probe = rclpy.create_node("probe", context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    for n in (robot, bridge, probe):
        ex.add_node(n)

    def spin(seconds=0.5, until=None):
        t_end = time.time() + seconds
        while time.time() < t_end:
            ex.spin_once(timeout_sec=0.01)
            if until is not None and until():
                return True
        return until() if until is not None else True

    yield {"robot": robot, "bridge": bridge, "probe": probe, "spin": spin}
    for n in (robot, bridge, probe):
        n.destroy_node()
    rclpy.shutdown(context=ctx)


def _with_context(cls, ctx, overrides=None):
    """Instantiate a Node subclass whose __init__ calls super().__init__(name) under `ctx`."""
    orig = rclpy.node.Node.__init__

    def patched(self, name, *a, **kw):
        kw.setdefault("context", ctx)
        if overrides:
            kw.setdefault("parameter_overrides", overrides)
        orig(self, name, *a, **kw)

    rclpy.node.Node.__init__ = patched
    try:
        return cls()
    finally:
        rclpy.node.Node.__init__ = orig


def _enable(g, on=True):
    cli = g["probe"].create_client(SetBool, "/ros_control_bridge/send_commands")
    assert g["spin"](3.0, until=cli.service_is_ready), "bridge service not up"
    fut = cli.call_async(SetBool.Request(data=on))
    assert g["spin"](3.0, until=fut.done)
    return fut.result()


def _ghost_from_real(robot, delta=0.0, joint="arm_left_1_joint"):
    names = list(robot.positions)
    pos = [robot.positions[n] + (delta if n == joint else 0.0) for n in names]
    return js(names, pos)


def test_sending_is_off_by_default_and_forwards_once_enabled(graph):
    g = graph
    robot, bridge, probe = g["robot"], g["bridge"], g["probe"]
    pub = probe.create_publisher(JointState, "/opensot/joint_states", 10)
    assert g["spin"](3.0, until=lambda: bridge.real_state is not None), "no /joint_states"

    start = robot.positions["arm_left_1_joint"]
    target = _ghost_from_real(robot, 0.05)
    for _ in range(20):
        pub.publish(target)
        g["spin"](0.02)
    assert robot.positions["arm_left_1_joint"] == pytest.approx(start), "forwarded while OFF"

    assert _enable(g).success
    ok = g["spin"](
        3.0,
        until=lambda: abs(robot.positions["arm_left_1_joint"] - (start + 0.05)) < 1e-6
        or pub.publish(target),
    )
    assert ok, "command not forwarded after enabling"


def test_jump_guard_blocks_a_stale_ghost(graph):
    g = graph
    robot, bridge, probe = g["robot"], g["bridge"], g["probe"]
    pub = probe.create_publisher(JointState, "/opensot/joint_states", 10)
    assert g["spin"](3.0, until=lambda: bridge.real_state is not None)
    start = robot.positions["arm_left_1_joint"]
    _enable(g)
    far = _ghost_from_real(robot, 1.0)  # 1 rad away
    for _ in range(30):
        pub.publish(far)
        g["spin"](0.02)
    assert not bridge.armed
    assert robot.positions["arm_left_1_joint"] == pytest.approx(start)


def test_base_topic_is_detected_and_twist_forwarded(graph):
    g = graph
    robot, bridge, probe = g["robot"], g["bridge"], g["probe"]
    joints = probe.create_publisher(JointState, "/opensot/joint_states", 10)
    base = probe.create_publisher(Twist, "/opensot/base_velocity_command", 10)
    assert g["spin"](3.0, until=lambda: bridge.real_state is not None)
    assert g["spin"](
        5.0, until=lambda: (bridge._resolve_base_publisher() or bridge.base_pub) is not None
    )
    assert bridge.base_type is Twist  # fake robot listens on cmd_vel_unstamped (PAL Alum)

    _enable(g)
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = 0.2, 0.1

    def step():
        joints.publish(_ghost_from_real(robot))  # arms the jump guard
        base.publish(cmd)
        return robot.base_msgs > 0 and robot.base_twist.linear.x == pytest.approx(0.2)

    assert g["spin"](3.0, until=step), "base twist not forwarded"


def test_emergency_stops_sending_controllers_and_base(graph):
    g = graph
    robot, bridge, probe = g["robot"], g["bridge"], g["probe"]
    em = probe.create_publisher(Bool, "/ros_control_bridge/emergency", 10)
    assert g["spin"](3.0, until=lambda: bridge.switch_client.service_is_ready())
    _enable(g)
    assert bridge.sending
    assert g["spin"](3.0, until=lambda: em.publish(Bool(data=True)) or not bridge.sending)
    assert g["spin"](3.0, until=lambda: "arm_left_controller" not in robot.active)
    assert "mobile_base_controller" not in robot.active


def test_restart_waits_for_the_solver_reset(graph):
    g = graph
    bridge, probe = g["bridge"], g["probe"]
    resets = []
    probe.create_subscription(Bool, "/streamdeck/reset_config", lambda m: resets.append(m.data), 10)
    restart = probe.create_publisher(Bool, "/ros_control_bridge/restart", 10)
    done = probe.create_publisher(Bool, "/tiago_pro/opensot/reset_complete", 1)
    assert g["spin"](3.0, until=lambda: bridge.real_state is not None)

    assert g["spin"](3.0, until=lambda: restart.publish(Bool(data=True)) or bool(resets))
    assert not bridge.sending and bridge.reset_deadline is not None  # waiting for the solver
    assert g["spin"](3.0, until=lambda: done.publish(Bool(data=True)) or bridge.sending)
    assert bridge.reset_deadline is None and not bridge.armed  # jump guard runs again


@pytest.mark.parametrize("graph", ["stamped"], indirect=True)
def test_base_topic_detects_stamped_controller(graph):
    g = graph
    bridge = g["bridge"]
    assert g["spin"](
        5.0, until=lambda: (bridge._resolve_base_publisher() or bridge.base_pub) is not None
    )
    assert bridge.base_type is rcb.TwistStamped
    assert bridge.base_pub.topic_name == "/mobile_base_controller/cmd_vel"
