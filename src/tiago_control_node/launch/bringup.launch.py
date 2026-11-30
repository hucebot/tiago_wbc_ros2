"""Bring up the whole-body controller for one robot profile (config/robots.yaml).

    ros2 launch tiago_control_node bringup.launch.py robot_model:=pro|dual [namespace:=...]

The capsule URDF, the solver node's name and the default namespace come from the
profile. The app nodes (solver + cartesian interface) run under `namespace`; the
robot_state_publishers, RViz, the static TF and the hardware-boundary topics
(/opensot/joint_states, /opensot/base_velocity_command) stay global: they are the
contract with the robot bridge and keep /tf a single tree.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from tiago_control_node.robots import available_robots, load_profile


def launch_setup(context, *args, **kwargs):
    robot_model = LaunchConfiguration("robot_model").perform(context)
    profile = load_profile(robot_model)
    namespace = LaunchConfiguration("namespace").perform(context) or profile.namespace

    control_pkg_share = FindPackageShare("tiago_control_node")
    rviz_config_file = PathJoinSubstitution([control_pkg_share, "rviz", "tiago_dual.rviz"])
    params_file = PathJoinSubstitution([control_pkg_share, "config", "params.yaml"])
    robot_description = {"robot_description": profile.load_urdf()}

    real_rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="real_robot_state_publisher",
        output="screen",
        arguments=["--ros-args", "--log-level", "WARN"],
        parameters=[robot_description, {"publish_frequency": 50.0}],
    )
    opensot_rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="opensot_robot_state_publisher",
        output="screen",
        arguments=["--ros-args", "--log-level", "WARN"],
        parameters=[robot_description, {"publish_frequency": 50.0, "frame_prefix": "opensot/"}],
        remappings=[
            ("/joint_states", "/opensot/joint_states"),
            ("robot_description", "opensot_robot_description"),
        ],
    )
    # opensot/world sits on the real base_footprint
    world_connector = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="opensot_world_connector",
        arguments=[
            *("--x", "0", "--y", "0", "--z", "0", "--roll", "0", "--pitch", "0", "--yaw", "0"),
            *("--frame-id", "base_footprint", "--child-frame-id", "opensot/world"),
        ],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
    )

    solver = Node(
        package="tiago_control_node",
        executable="wbc_node",
        name=profile.node_name,  # params.yaml section
        output="screen",
        parameters=[params_file],
        additional_env={"ROBOT_MODEL": profile.name},
    )
    cartesian_interface = Node(
        package="tiago_control_node",
        executable="cartesian_interface_node",
        name="cartesian_interface_node",
        output="screen",
        parameters=[params_file, robot_description, {"robot_model": profile.name}],
    )

    app = TimerAction(
        period=2.0,
        actions=[GroupAction([PushRosNamespace(namespace), solver, cartesian_interface])],
    )
    return [world_connector, real_rsp, opensot_rsp, rviz, app]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_model",
                default_value="pro",
                description=f"Robot profile from config/robots.yaml: {', '.join(available_robots())}",
            ),
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="Namespace of the app nodes (default: the profile's, e.g. tiago_pro)",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
