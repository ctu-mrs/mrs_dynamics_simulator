#!/usr/bin/env python3

import launch
import os

from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    LaunchConfiguration,
    IfElseSubstitution,
    PythonExpression,
    PathJoinSubstitution,
    EnvironmentVariable,
)

from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    ld = launch.LaunchDescription()

    pkg_name = "mrs_dynamics_simulator"

    pkg_share_path = get_package_share_directory(pkg_name)

    # #{ name

    # the node's name, i.e., the namespace of all the vehicle topics: /<name>/<vehicle_name>/...
    name = LaunchConfiguration('name')

    ld.add_action(DeclareLaunchArgument(
        'name',
        default_value="dynamics_simulator",
        description="The name of the simulator node, the vehicles' topics are under /<name>/<vehicle_name>/...",
    ))

    # #} end of name

    # #{ vehicle_poses_topic

    vehicle_poses_topic = LaunchConfiguration('vehicle_poses_topic')

    ld.add_action(DeclareLaunchArgument(
        'vehicle_poses_topic',
        default_value="~/vehicle_poses",
        description="The topic with the poses of all the vehicles (geometry_msgs/PoseArray)",
    ))

    # #} end of vehicle_poses_topic

    # #{ custom_config

    custom_config = LaunchConfiguration('custom_config')

    ld.add_action(DeclareLaunchArgument(
        'custom_config',
        default_value="",
        description="Path to the custom configuration file. The path can be absolute, starting with '/' or relative to the current working directory",
    ))

    # behaviour:
    #     custom_config == "" => custom_config: ""
    #     custom_config == "/<path>" => custom_config: "/<path>"
    #     custom_config == "<path>" => custom_config: "$(pwd)/<path>"
    custom_config = IfElseSubstitution(
            condition=PythonExpression(['"', custom_config, '" != "" and ', 'not "', custom_config, '".startswith("/")']),
            if_value=PathJoinSubstitution([EnvironmentVariable('PWD'), custom_config]),
            else_value=custom_config
    )

    # #} end of custom_config

    # the vehicle types load their own model configs from their packages,
    # anything here (or in the custom config) overrides them
    simulator_configs = [
        pkg_share_path + '/config/dynamics_simulator.yaml',
        pkg_share_path + '/config/vehicles.yaml',
        # IMU noise shaping filters, shared by all the vehicles
        pkg_share_path + '/config/imu_noise_filters.yaml',
    ]

    ld.add_action(ComposableNodeContainer(

        namespace='',
        name=[name, '_container'],
        package='rclcpp_components',
        executable='component_container_events_cbg',
        output="screen",

        parameters=[
            {'thread_num': os.cpu_count()},
        ],

        composable_node_descriptions=[

            ComposableNode(

                package=pkg_name,
                plugin='mrs_dynamics_simulator::DynamicsSimulator',
                namespace='',
                name=name,
                parameters=[
                    {'simulator_configs': simulator_configs},
                    {'custom_config': custom_config},
                ],

                remappings=[
                    ("~/clock_out", "/clock"),
                    ("~/vehicle_poses_out", vehicle_poses_topic),
                    ("~/markers_out", "~/markers"),
                ],
            )

        ],

    ))

    return ld
