#!/usr/bin/env python3
"""Lite3 导航启动文件（无 Robonix，纯 ROS 2 标准栈）。

启动内容：
  1. Livox MID-360s 雷达驱动          -> /livox/lidar, /livox/imu
  2. robot_state_publisher（Lite3.urdf）-> base_link -> livox_frame / 相机 TF
  3. pointcloud_to_laserscan          -> /scan_raw（高度切片 0.2~1.0m）
  4. 斑点滤波 scan_filter             -> /scan（去掉孤立点）
  5. Nav2 bringup（map_server + amcl + planner + controller）
  6. transfer 底盘桥                  -> /cmd_vel、/odom、odom->base_link
  7. RViz2（Nav2 默认视图，含航点跟随面板）

用法：
  ros2 launch ~/lite3_ws/launch/nav2_lite3.launch.py
  ros2 launch ~/lite3_ws/launch/nav2_lite3.launch.py use_rviz:=false   # 不启动 RViz

发目标点：
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MAP_YAML = '/home/sugar/lite3_ws/maps/lite3_grid.yaml'
NAV2_PARAMS = '/home/sugar/lite3_ws/config/nav2_lite3.yaml'


def generate_launch_description():
    livox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('livox_ros_driver2'),
            'launch_ROS2', 'msg_MID360s_launch.py'))
    )

    # 机器人模型：提供 base_link -> livox_frame / 相机 等 TF（URDF 里 livox 外参
    # 与本机实测一致 0.045,0,0.10），因此不再单独发静态 TF
    robot_desc = open('/home/sugar/lite3_ws/urdf/Lite3.urdf').read()
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_desc}],
    )

    # 控制心跳：高层协议要求 10Hz 发送 0x21040001，否则狗忽略 /cmd_vel
    heartbeat = ExecuteProcess(
        cmd=['python3', '/home/sugar/lite3_ws/tools/heartbeat.py'],
        output='screen',
    )

    # 3D 点云 -> 2D 激光（供 AMCL 使用）
    pcl_to_scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        remappings=[('cloud_in', '/livox/lidar'), ('scan', '/scan_raw')],
        parameters=[{
            'target_frame': 'base_link',
            'transform_tolerance': 0.1,
            'min_height': 0.20,
            'max_height': 1.00,
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0087,
            'scan_time': 0.1,
            'range_min': 0.30,
            'range_max': 20.0,
            'use_inf': True,
        }],
    )

    # 斑点滤波：/scan_raw -> /scan（去掉自身腿/机身的孤立点，防止假墙）
    scan_filter = ExecuteProcess(
        cmd=['python3', '/home/sugar/lite3_ws/tools/scan_filter.py'],
        output='screen',
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'),
            'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': MAP_YAML,
            'params_file': NAV2_PARAMS,
            'use_sim_time': 'false',
            'autostart': 'true',
        }.items(),
    )

    # 底盘桥（接收 /cmd_vel，并把狗的状态转成 /odom + TF）
    transfer_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            '/home/sugar/lite3_ws/install/transfer/share/transfer/launch/transfer_launch.py')
    )

    # RViz2 + Nav2 默认视图：2D Pose Estimate 定位、Nav2 Goal / Waypoint 航点跟随
    use_rviz = LaunchConfiguration('use_rviz')
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='是否启动 RViz2（含 Nav2 航点面板）')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(
            get_package_share_directory('nav2_bringup'),
            'rviz', 'nav2_default_view.rviz')],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return LaunchDescription([
        declare_use_rviz,
        livox_launch,
        robot_state_pub,
        heartbeat,
        pcl_to_scan,
        scan_filter,
        nav2,
        transfer_launch,
        rviz,
    ])
