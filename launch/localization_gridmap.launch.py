import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # 雷达驱动（与建图时一致）
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('livox_ros_driver2'),
                         'launch_ROS2', 'msg_MID360s_launch.py')
        )
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_livox_frame',
        arguments=[
            '--x', '0.045', '--y', '0.0', '--z', '0.10',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'livox_frame',
        ],
        output='screen',
    )

    imu_filter = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter',
        output='screen',
        remappings=[
            ('imu/data_raw', '/livox/imu'),
            ('imu/data', '/imu/data'),
        ],
        parameters=[{
            'use_mag': False,
            'publish_tf': False,
            'world_frame': 'enu',
            'gain': 0.1,
        }],
    )

    icp_odometry = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        output='screen',
        remappings=[
            ('scan_cloud', '/livox/lidar'),
            ('odom', '/odom'),
            ('imu', '/imu/data'),
        ],
        parameters=[{
            'subscribe_scan': False,
            'subscribe_scan_cloud': True,
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'publish_tf': True,
            'approx_sync': True,
            'imu_frame_id': 'livox_frame',
            'wait_imu_to_init': True,
            'Odom/ResetCountdown': '1',
            'OdomF2M/MaxSize': '1000',
            'Icp/MaxCorrespondenceDistance': '0.1',
            'Vis/CorGuessWinSize': '10',
        }],
    )

    # 加载已有数据库，进入 localization 模式，输出 2D 占据栅格
    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        remappings=[
            ('scan_cloud', '/livox/lidar'),
            ('odom', '/odom'),
        ],
        parameters=[{
            'subscribe_scan_cloud': True,
            'subscribe_rgb': False,
            'subscribe_depth': False,
            'subscribe_stereo': False,
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'map_frame_id': 'map',
            'database_path': os.path.expanduser('~/.ros/rtabmap_3d.db'),
            'Reg/Strategy': '1',
            'Reg/Force3DoF': 'false',
            # 关键：2D 栅格（OccupancyGrid），Nav2 可直接使用
            'Grid/3D': 'false',
            'Grid/Sensor': '0',
            'Grid/RayTracing': 'true',
            'Grid/CellSize': '0.05',
            'Grid/RangeMax': '5.0',
            'Grid/RangeMin': '0.3',
            'Grid/DepthMin': '0.3',
            'Grid/DepthMax': '4.5',
            # 必须 true（建图模式）才会基于 WM 里的全部节点重建全局栅格
            'Mem/IncrementalMemory': 'true',
            # 短期记忆上限：默认 10 只保留最近 10 个节点，导致栅格只覆盖局部；
            # 调大后 local map 包含全部历史节点，才能生成整屋栅格
            'Mem/STMSize': '1200',
            'Rtabmap/DetectionRate': '1.0',
            'tf_tolerance': 0.5,
            # 即使没有新关键帧也持续发布地图（否则加载后 local map=0 不输出栅格）
            'map_always_update': True,
        }],
    )

    return LaunchDescription([lidar, static_tf, imu_filter, icp_odometry, rtabmap])
