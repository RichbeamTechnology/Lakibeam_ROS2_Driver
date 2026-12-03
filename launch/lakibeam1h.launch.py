"""Receive-only LakiBeam1H / 1H Pro; one socket can publish both topics."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "hostip": ("0.0.0.0", str),
        "sensorip": ("192.168.198.2", str),
        "port": ("2368", int),
        "frame_id": ("laser", str),
        "output_type": ("both", str),
        "scan_topic": ("scan", str),
        "pcd_topic": ("pcd", str),
        "inverted": ("false", bool),
        "angle_offset": ("0.0", float),
        "range_min": ("0.0", float),
        "range_max": ("100.0", float),
        "qos_reliability": ("reliable", str),
    }
    arguments = [DeclareLaunchArgument(name, default_value=value)
                 for name, (value, _) in defaults.items()]
    parameters = {name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                  for name, (_, kind) in defaults.items()}
    return LaunchDescription(arguments + [Node(
        package="lakibeam1", executable="lakibeam1h_node", name="lakibeam1h",
        parameters=[parameters], output="screen")])
