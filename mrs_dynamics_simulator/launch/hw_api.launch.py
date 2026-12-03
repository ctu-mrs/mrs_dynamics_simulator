#!/usr/bin/env python3

# A drop-in replacement of the MRS Multirotor Simulator's "hw_api.launch.py": the same launch arguments,
# connects the MRS UAV System's HW API to the multirotor "<uav_name>" of the simulator launched by
# "multirotor_simulator.launch.py" (/multirotor_simulator/<uav_name>/...).
#
# The HW API plugin itself lives in mrs_dynamics_simulator_vehicles (multirotor_hw_api.launch.py).

import launch
import os

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    ld = launch.LaunchDescription()

    ld.add_action(DeclareLaunchArgument(
        'uav_name',
        default_value=os.getenv('UAV_NAME', "uav1"),
        description="The uav name used for namespacing.",
    ))

    ld.add_action(DeclareLaunchArgument(
        'custom_config',
        default_value="",
        description="Path to the custom configuration file. The path can be absolute, starting with '/' or relative to the current working directory",
    ))

    ld.add_action(DeclareLaunchArgument(
        'platform_config',
        default_value="",
        description="Path to the platform configuration file. The path can be absolute, starting with '/' or relative to the current working directory",
    ))

    ld.add_action(DeclareLaunchArgument(
        'use_sim_time',
        default_value=os.getenv('USE_SIM_TIME', "true"),
        description="Should the node subscribe to sim time?",
    ))

    ld.add_action(DeclareLaunchArgument(
        'simulator_name',
        default_value="multirotor_simulator",
        description="The name of the simulator node, i.e., its topics are /<simulator_name>/<uav_name>/...",
    ))

    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(get_package_share_directory('mrs_dynamics_simulator_vehicles') + '/launch/multirotor_hw_api.launch.py'),
        launch_arguments={
            arg: LaunchConfiguration(arg) for arg in ['uav_name', 'custom_config', 'platform_config', 'use_sim_time', 'simulator_name']
        }.items(),
    ))

    return ld
