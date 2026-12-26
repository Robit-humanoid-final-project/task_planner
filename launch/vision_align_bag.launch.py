import os
import re
from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


DEFAULT_TOPICS = (
    "/vision_packages",
    "/vision_feedback",
    "/vision_command",
    "/world_model",
    "/nav_command",
    "/nav_feedback",
    "/master2ik",
    "/mcl_debug",
    "/gamecontroldata",
    "/TeamData",
    "/Imu",
    "/ikend",
    "/ikcoordinate",
    "/walk_pattern",
    "/Landing_Time_Control",
    "/COM",
    "/dynamixel_control",
    "/motor_status",
    "/motor_telemetry",
    "/ik_motor_diagnostic",
    "/dynamixel_hardware_diagnostic",
    "/kick_flag",
    "/kick_flag_end",
    "/rosout",
)


def start_recorder(context):
    topics = [topic.strip() for topic in LaunchConfiguration("topics").perform(context).split(",")
              if topic.strip()]
    if not topics:
        raise ValueError("topics must contain at least one ROS topic")
    topic_pattern = "^(" + "|".join(
        re.escape(topic if topic.startswith("/") else "/" + topic) for topic in topics
    ) + ")$"

    output = Path(LaunchConfiguration("output").perform(context)).expanduser()
    output.parent.mkdir(parents=True, exist_ok=True)

    return [
        ExecuteProcess(
            cmd=[
                "ros2", "bag", "record", "-s", "mcap",
                "-o", str(output),
                "--exclude-topic-types", "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage",
                "--regex", topic_pattern,
            ],
            output="screen",
        )
    ]


def generate_launch_description():
    output = os.path.join("vision_align_bags", "vision_align_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
    return LaunchDescription([
        DeclareLaunchArgument("output", default_value=output,
                              description="Bag directory, relative to the current working directory"),
        DeclareLaunchArgument("topics", default_value=",".join(DEFAULT_TOPICS),
                              description="Comma-separated ROS topics to record"),
        OpaqueFunction(function=start_recorder),
    ])
