from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("config")
    default_config = PathJoinSubstitution([
        FindPackageShare("vacuum_bringup"), "config", "robot.yaml"
    ])

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="ROS 2 parameter YAML file"),
        Node(
            package="vacuum_bringup", executable="pressure_sensor",
            name="pressure_sensor_1", parameters=[config],
            remappings=[("pressure", "/vacuum_1")], output="screen",
        ),
        Node(
            package="vacuum_bringup", executable="pressure_sensor",
            name="pressure_sensor_2", parameters=[config],
            remappings=[("pressure", "/vacuum_2")], output="screen",
        ),
        Node(
            package="vacuum_cpp", executable="vacuum_status",
            name="vacuum_status_node", output="screen",
        ),
        Node(
            package="vacuum_bringup", executable="status_reader",
            name="vacuum_status_reader", output="screen",
        ),
    ])
