from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # 只加载已有数据库，输出 2D 栅格（/grid_map）
    # Python 字典传参，bool/string 类型明确，不会出现 YAML 解析歧义
    rtabmap = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'database_path': '/home/sugar/.ros/rtabmap_3d.db',
            'subscribe_depth': False,
            'subscribe_rgb': False,
            'subscribe_scan_cloud': True,
            'subscribe_odom': False,
            'frame_id': 'base_link',
            'Mem/IncrementalMemory': 'false',
            'Grid/3D': 'false',
            'Grid/CellSize': '0.05',
            'Grid/RangeMax': '5.0',
            'Grid/FromScan': 'true',
            'Grid/DepthMin': '0.3',
            'Grid/DepthMax': '4.5',
            'RGBD/LinearUpdate': '0.0',
            'RGBD/AngularUpdate': '0.0',
        }],
    )

    return LaunchDescription([rtabmap])
