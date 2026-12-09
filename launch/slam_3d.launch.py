import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# 注意：rtabmap 参数直接内联在下方，修改参数请改这里


def generate_launch_description():
    # 1) 雷达驱动：MID-360s（PointCloud2 + IMU）
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('livox_ros_driver2'),
                         'launch_ROS2', 'msg_MID360s_launch.py')
        )
    )

    # 2) base_link -> livox_frame 的安装外参（雷达在机体上的位置，按实测调整）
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

    # 2.5) IMU 姿态融合：Livox 原始 IMU 没有 orientation，用 Madgwick 补上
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
            'use_mag': False,        # Livox 无磁力计
            'publish_tf': False,     # 不发 TF，只补 orientation
            'world_frame': 'enu',
            'gain': 0.1,
        }],
    )

    # 3) 激光里程计：消费 /livox/lidar，发布 /odom 与 odom->base_link TF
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
            # 接入雷达内置 IMU（200Hz），提供角速度/重力方向，改善转弯时的运动畸变
            'imu_frame_id': 'livox_frame',
            'wait_imu_to_init': True,
            # 配准失败时自动重置，避免恒定速度模型发散后永久锁死在错误位姿
            'Odom/ResetCountdown': '1',
            # ICP 提速：减少特征点与对应点搜索范围
            'OdomF2M/MaxSize': '1000',
            'Icp/MaxCorrespondenceDistance': '0.1',
            'Vis/CorGuessWinSize': '10',
        }],
    )

    # 4) 3D SLAM 建图
    # 注意：不清空旧数据库。想从零建图，先执行 rm -f ~/.ros/rtabmap_3d.db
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
            # ROS 层参数
            'subscribe_scan_cloud': True,
            'subscribe_rgb': False,
            'subscribe_depth': False,
            'subscribe_stereo': False,
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'map_frame_id': 'map',
            'database_path': os.path.expanduser('~/.ros/rtabmap_3d.db'),
            # RTAB-Map 内部参数（含斜杠）必须用字符串传值
            'Reg/Strategy': '1',
            'Reg/Force3DoF': 'false',
            # true = 3D 点云（保留高度，用于可视化/导出 PCD）
            # 若改成 false，/cloud_map 会变成 2D 投影，点云会塌成一个平面
            'Grid/3D': 'true',
            'Grid/Sensor': '0',
            'Grid/RayTracing': 'true',
            'Grid/CellSize': '0.1',
            'Grid/RangeMax': '40.0',
            'Grid/RangeMin': '0.5',
            'Mem/IncrementalMemory': 'true',
            'Rtabmap/DetectionRate': '1.0',
            # icp_odometry 处理慢（约 0.4s/帧），放宽等 TF 的容忍度，避免大量 extrapolation 警告
            'tf_tolerance': 0.5,
            # 位移/转向超过阈值才建新节点，避免静止时 ICP 漂移产生大量重复帧
            'RGBD/LinearUpdate': '0.3',
            'RGBD/AngularUpdate': '0.3',
        }],
    )

    # 说明：transfer 只有在收到狗的运动数据时才会发布 /odom 与 TF。
    # 若狗未上电/未连接，rtabmap 会因缺少 odom->base_link 而无法工作，
    # 因此这里保留 icp_odometry 作为兜底里程计。
    # 注意：若确认 transfer 已正常输出 /odom，可注释掉 icp_odometry 避免双发布者冲突。
    return LaunchDescription([lidar, static_tf, imu_filter, icp_odometry, rtabmap])
