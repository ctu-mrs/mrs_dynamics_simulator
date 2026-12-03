#!/usr/bin/env python3

# A drop-in replacement of the MRS Multirotor Simulator's "multirotor_simulator.launch.py":
# the same launch arguments, node name (/multirotor_simulator/<uav_name>/...) and topics.
# The configs of the MRS Multirotor Simulator are accepted as well, see the README.

import launch

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    ld = launch.LaunchDescription()

    ld.add_action(DeclareLaunchArgument(
        'custom_config',
        default_value="",
        description="Path to the custom configuration file. The path can be absolute, starting with '/' or relative to the current working directory",
    ))

    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(get_package_share_directory('mrs_dynamics_simulator') + '/launch/dynamics_simulator.launch.py'),
        launch_arguments={
            'custom_config': LaunchConfiguration('custom_config'),
            'name': 'multirotor_simulator',
            'vehicle_poses_topic': '~/uav_poses',
        }.items(),
    ))

    return ld
