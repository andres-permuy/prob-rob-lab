"""Run the offline final project in the existing lab package."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Launch one replay without starting Gazebo.
    Returns: The bag argument and installed lab executable.
    """
    # This is an offline reader, so it takes a path without ROS node arguments.
    prefix = Path(get_package_prefix('prob_rob_labs'))
    program = prefix / 'lib' / 'prob_rob_labs' / 'final_project'
    recordings = prefix / 'share' / 'prob_rob_labs' / 'reference_ros_bag'
    return LaunchDescription([
        DeclareLaunchArgument('bag', default_value=str(recordings),
                              description='One recording or the bundled replay collection'),
        ExecuteProcess(cmd=[str(program), LaunchConfiguration('bag')], output='screen'),
    ])
