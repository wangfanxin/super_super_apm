"""Publish one physical MID-360 as the point and IMU inputs used by Super-LIO."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    driver = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        namespace="/",
        output="screen",
        parameters=[{
            "user_config_path": ParameterValue(LaunchConfiguration("config"), value_type=str),
            "xfer_format": 1,
            "data_src": 0,
            "multi_topic": 0,
            "output_data_type": 0,
            "publish_freq": 10.0,
            "frame_id": "livox_frame",
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("config", description="Absolute path to the measured MID-360 network JSON"),
        RegisterEventHandler(OnProcessExit(
            target_action=driver,
            on_exit=[EmitEvent(event=Shutdown(reason="MID-360 driver exited"))],
        )),
        driver,
    ])
