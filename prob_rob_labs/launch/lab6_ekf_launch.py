import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('prob_rob_labs')
    default_map = os.path.join(pkg, 'config', 'landmarks.yaml')
    sim = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('map_file', default_value=default_map),
        DeclareLaunchArgument('enable_updates', default_value='true'),
        DeclareLaunchArgument('csv_path', default_value='disabled'),
        DeclareLaunchArgument('q_scale_d', default_value='1.0'),
        DeclareLaunchArgument('q_scale_theta', default_value='1.0'),
        DeclareLaunchArgument('distance_offset', default_value='0.0'),
        DeclareLaunchArgument('gate_chi2', default_value='0.0'),
        DeclareLaunchArgument('init_offset_x', default_value='0.0'),
        DeclareLaunchArgument('init_offset_y', default_value='0.0'),
        DeclareLaunchArgument('init_offset_yaw', default_value='0.0'),
        DeclareLaunchArgument('init_std_xy', default_value='0.0'),
        DeclareLaunchArgument('init_std_theta', default_value='0.0'),
        DeclareLaunchArgument('log_innovation', default_value='false'),
        # set start_vision:=true unless landmark_vision_launch.py is already running
        DeclareLaunchArgument('start_vision', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'landmark_vision_launch.py')),
            condition=IfCondition(LaunchConfiguration('start_vision'))),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'world', '--child-frame-id', 'map'],
             parameters=[sim]),
        Node(package='prob_rob_labs', executable='ekf_localization', output='screen',
             parameters=[sim, {'map_file': LaunchConfiguration('map_file'),
                               'enable_updates': LaunchConfiguration('enable_updates'),
                               'q_scale_d': LaunchConfiguration('q_scale_d'),
                               'q_scale_theta': LaunchConfiguration('q_scale_theta'),
                               'distance_offset': LaunchConfiguration('distance_offset'),
                               'gate_chi2': LaunchConfiguration('gate_chi2'),
                               'init_offset_x': LaunchConfiguration('init_offset_x'),
                               'init_offset_y': LaunchConfiguration('init_offset_y'),
                               'init_offset_yaw': LaunchConfiguration('init_offset_yaw'),
                               'init_std_xy': LaunchConfiguration('init_std_xy'),
                               'init_std_theta': LaunchConfiguration('init_std_theta'),
                               'log_innovation': LaunchConfiguration('log_innovation')}]),
        Node(package='prob_rob_labs', executable='ekf_pose_error', output='screen',
             parameters=[sim, {'csv_path': LaunchConfiguration('csv_path')}]),
        Node(package='prob_rob_labs', executable='map_odom_tf', output='screen', parameters=[sim]),
    ])
