from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = PathJoinSubstitution([
        FindPackageShare("vacuum_description"), "urdf", "robot.urdf.xacro"
    ])
    description = ParameterValue(
        Command([FindExecutable(name="xacro"), ' "', model, '"']),
        value_type=str,
    )
    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[{"robot_description": description}],
            output="screen",
        ),
        Node(
            package="vacuum_description",
            executable="camera_joint_state",
            name="camera_joint_state",
            output="screen",
        ),
    ])
