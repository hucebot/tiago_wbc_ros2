"""The whole chain without hardware: solver + RViz (bringup) + ros_control_bridge + fake robot.

    ros2 launch tiago_control_node sim_robot.launch.py robot_model:=pro [send_commands:=true]

The bridge starts with sending off, as on the robot: enable it with
    ros2 service call /ros_control_bridge/send_commands std_srvs/srv/SetBool "{data: true}"
then drag the RViz markers; the fake robot's joints (/joint_states) follow.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_model = LaunchConfiguration("robot_model")
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("tiago_control_node"), "launch", "bringup.launch.py"]
            )
        ),
        launch_arguments={"robot_model": robot_model}.items(),
    )
    fake_robot = Node(
        package="tiago_control_node",
        executable="fake_robot",
        output="screen",
        parameters=[{"robot_model": robot_model, "base_topic": LaunchConfiguration("base_topic")}],
    )
    bridge = Node(
        package="tiago_control_node",
        executable="ros_control_bridge",
        output="screen",
        parameters=[
            {
                "robot_model": robot_model,
                "send_commands": ParameterValue(
                    LaunchConfiguration("send_commands"), value_type=bool
                ),
            }
        ],
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_model", default_value="pro"),
            DeclareLaunchArgument("send_commands", default_value="false"),
            DeclareLaunchArgument(
                "base_topic",
                default_value="/mobile_base_controller/cmd_vel_unstamped",
                description="where the fake base listens (the bridge auto-detects it)",
            ),
            fake_robot,
            bridge,
            bringup,
        ]
    )
