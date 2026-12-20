#!/usr/bin/python3
"""E10 step 5: review and drag-correct semantic rooms on a saved map (no robot needed).

ros2 launch dynamuhsim_navigation room_edit.launch.py map:=$HOME/maps/corridor_new.yaml
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from dynamuhsim_control.semantic_map import SemanticMap, rooms_path_for_map


def _setup(context, *args, **kwargs):
    map_yaml = str(Path(os.path.expanduser(LaunchConfiguration("map").perform(context))).resolve(strict=True))
    rooms_file = LaunchConfiguration("rooms_file").perform(context).strip() or rooms_path_for_map(map_yaml)
    rooms_file = str(Path(os.path.expanduser(rooms_file)).resolve())
    if Path(rooms_file).exists():
        SemanticMap.load(rooms_file)
    return [
        LogInfo(msg=f"Editing {rooms_file} on {map_yaml}. Drag the green disc to move, the ring to rotate; "
                    "right-click a room to delete. Every change is saved immediately."),
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[{"yaml_filename": map_yaml, "frame_id": "map"}], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_room_edit",
             parameters=[{"autostart": True, "node_names": ["map_server"]}], output="screen"),
        Node(package="dynamuhsim_navigation", executable="room_marker_node.py", name="room_marker_node",
             parameters=[{"rooms_file": rooms_file, "map_yaml": map_yaml, "mode": "edit", "frame_id": "map"}],
             output="screen"),
    ]


def generate_launch_description():
    nav_share = get_package_share_directory("dynamuhsim_navigation")
    return LaunchDescription([
        SetEnvironmentVariable(name="DISPLAY", value=os.environ.get("DISPLAY", ":1")),
        DeclareLaunchArgument("map", description="Saved SLAM map YAML, e.g. ~/maps/corridor_new.yaml"),
        DeclareLaunchArgument("rooms_file", default_value="",
                              description="Rooms YAML; default <map>_rooms.yaml next to the map."),
        DeclareLaunchArgument("rviz", default_value="true"),
        OpaqueFunction(function=_setup),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", os.path.join(nav_share, "rviz", "rooms.rviz")], output="screen"),
    ])
