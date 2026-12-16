"""Replay a facade flight with Point-LIO, aircraft aiding and fusion."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('aerial_bringup')
    sim = {'use_sim_time': ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)}
    play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', LaunchConfiguration('bag_path'),
             '--clock', '--topics', '/livox/lidar', '/livox/imu',
             '/dji_osdk_ros/velocity', '/dji_osdk_ros/attitude',
             '/ublox_vel', '/ublox_fix'],
        output='screen', condition=IfCondition(LaunchConfiguration('start_bag')))
    return LaunchDescription([
        DeclareLaunchArgument('bag_path', default_value=''),
        DeclareLaunchArgument('start_bag', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('aiding', default_value='true'),
        DeclareLaunchArgument(
            'point_lio_config',
            default_value=share + '/config/point_lio_levelled.yaml'),
        # LiDAR IMU to aircraft body: yaw, pitch, roll in degrees
        DeclareLaunchArgument('mount_ypr_deg', default_value='[0.0, 28.7, 0.9]'),
        Node(package='livox_pointcloud_adapter',
             executable='livox_to_pointcloud2', output='screen',
             parameters=[sim, {'input_topic': '/livox/lidar',
                               'output_topic': '/livox/points'}]),
        Node(package='aerial_fusion', executable='fusion_node',
             output='screen',
             parameters=[sim, {'mount_ypr_deg': ParameterValue(
                 LaunchConfiguration('mount_ypr_deg'))}]),
        Node(package='point_lio', executable='pointlio_mapping',
             name='laser_mapping', output='screen',
             parameters=[LaunchConfiguration('point_lio_config'), sim, {
                 'use_imu_as_input': True,
                 'prop_at_freq_of_imu': True,
                 'check_satu': True,
                 'init_map_size': 10,
                 'point_filter_num': 1,
                 'space_down_sample': True,
                 'filter_size_surf': 0.1,
                 'filter_size_map': 0.1,
                 'cube_side_length': 6000.0,
                 'runtime_pos_log_enable': False,
                 'aiding.enable': ParameterValue(
                     LaunchConfiguration('aiding'), value_type=bool),
             }]),
        TimerAction(period=4.0, actions=[play]),
    ])
