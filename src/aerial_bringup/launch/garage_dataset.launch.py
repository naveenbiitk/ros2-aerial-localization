from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    workspace_root = Path(get_package_share_directory('aerial_bringup')).parents[3]
    default_bag = str(workspace_root / 'data' / 'bags' / 'garage_cart_1_alt_fixed')
    default_map = str(workspace_root / 'data' / 'maps' / 'garage.pcd')

    bag_arg = DeclareLaunchArgument('bag_path', default_value=default_bag)
    map_arg = DeclareLaunchArgument('map_path', default_value=default_map)
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    start_bag_arg = DeclareLaunchArgument('start_bag', default_value='true')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='false')
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution([
            FindPackageShare('aerial_bringup'),
            'rviz',
            'slam.rviz',
        ]),
    )

    point_lio_config = PathJoinSubstitution([
        FindPackageShare('aerial_bringup'),
        'config',
        'point_lio_garage.yaml',
    ])

    bag_play = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'play', LaunchConfiguration('bag_path'), '--clock',
            '--topics', '/livox/lidar', '/livox/imu', '/ublox_fix', '/bno085/raw',
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_bag')),
    )

    adapter = Node(
        package='livox_pointcloud_adapter',
        executable='livox_to_pointcloud2',
        name='livox_to_pointcloud2',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'input_topic': '/livox/lidar',
            'output_topic': '/livox/points',
        }],
    )

    point_lio = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='laser_mapping',
        output='screen',
        parameters=[
            point_lio_config,
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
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
            },
        ],
    )

    gnss = Node(
        package='gnss_localization',
        executable='navsat_to_enu',
        name='navsat_to_enu',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'input_topic': '/ublox_fix',
            'odom_topic': '/gnss/odom',
            'path_topic': '/gnss/path',
        }],
    )

    relocalization = Node(
        package='map_relocalization',
        executable='map_relocalization_node',
        name='map_relocalization',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'map_path': LaunchConfiguration('map_path'),
            'scan_topic': '/cloud_registered',
            'odom_topic': '/aft_mapped_to_init',
            'voxel_size': 0.5,
            'max_correspondence_distance': 2.0,
            'auto_initialize': True,
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        bag_arg,
        map_arg,
        use_sim_time_arg,
        start_bag_arg,
        rviz_arg,
        rviz_config_arg,
        bag_play,
        adapter,
        point_lio,
        gnss,
        relocalization,
        rviz,
    ])
