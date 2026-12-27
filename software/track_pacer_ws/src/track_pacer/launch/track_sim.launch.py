"""Launch the track pacing node with the Phase 1 parameter set.

PX4 SITL (Gazebo) and the uXRCE-DDS agent run OUTSIDE this launch file,
each in its own terminal - see README.md for the 3-terminal workflow.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    config = os.path.join(
        get_package_share_directory('track_pacer'),
        'config',
        'track_params.yaml',
    )

    return LaunchDescription([
        Node(
            package='track_pacer',
            executable='pacer_node',
            name='pacer_node',
            output='screen',
            parameters=[config],
        ),
    ])

