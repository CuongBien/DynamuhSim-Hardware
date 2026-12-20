#!/usr/bin/python3
"""E11: room-sign OCR node (run next to navigation.launch.py or a bag replay).

ros2 launch dynamuhsim_navigation room_ocr.launch.py
ros2 launch dynamuhsim_navigation room_ocr.launch.py use_sim_time:=true   # with ros2 bag play --clock
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

from dynamuhsim_control.room_ocr_launch import DEFAULT_VENV_PYTHON, room_ocr_actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ocr_python", default_value=DEFAULT_VENV_PYTHON,
                              description="Python with torch/transformers/onnxruntime; empty = system python3"),
        DeclareLaunchArgument("model_dir", default_value="", description="Override model_dir from the YAML"),
        DeclareLaunchArgument("allowed_rooms", default_value="", description="Comma-separated known rooms"),
        DeclareLaunchArgument("room_pattern", default_value="", description="Override room_pattern"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=lambda context: room_ocr_actions(context)),
    ])
