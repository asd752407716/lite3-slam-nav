#!/bin/bash
# 清空 SLAM 地图数据，从零开始重新采集
# 用法: bash ~/lite3_ws/tools/reset_map.sh

echo "[1/4] 停止 SLAM 相关进程..."
pkill -9 -f slam_3d.launch.py 2>/dev/null
pkill -9 -f livox_ros_driver2 2>/dev/null
pkill -9 -f icp_odometry 2>/dev/null
pkill -9 -f rtabmap_slam 2>/dev/null
pkill -9 -f "tools/live_map.py" 2>/dev/null
sleep 2

echo "[2/4] 释放雷达端口检查..."
CNT=$(ss -uan 2>/dev/null | grep -c 56000)
echo "  56000 端口 socket 数: $CNT (应为 0)"

echo "[3/4] 删除数据库和所有缓存..."
rm -f ~/.ros/rtabmap_3d.db ~/.ros/rtabmap_3d.db-wal ~/.ros/rtabmap_3d.db-shm
rm -f ~/.ros/rtabmap_3d.db.bak* ~/.ros/rtabmap_3d.db.old
rm -f ~/.ros/rtabmap.db ~/.ros/rtabmap.db-wal ~/.ros/rtabmap.db-shm
rm -f ~/live_map.json ~/live_map.json.*.tmp
rm -f ~/lite3_map.pcd ~/lite3_map_view.html

echo "[4/4] 清理结果确认..."
if ls ~/.ros/rtabmap_3d.db >/dev/null 2>&1; then
  echo "  [警告] 数据库仍存在"
else
  echo "  [OK] 数据库已清空"
fi
if ls ~/live_map.json >/dev/null 2>&1; then
  echo "  [警告] 点云缓存仍存在"
else
  echo "  [OK] 点云缓存已清空"
fi

echo ""
echo "完成。重新采集请依次执行："
echo ""
echo "  终端1 (SLAM):"
echo "    cd ~/lite3_ws && source /opt/ros/humble/setup.bash && source install/setup.bash"
echo "    ros2 launch ~/lite3_ws/launch/slam_3d.launch.py"
echo ""
echo "  终端2 (实时导出):"
echo "    cd ~/lite3_ws && source /opt/ros/humble/setup.bash && source install/setup.bash"
echo "    python3 ~/lite3_ws/tools/live_map.py"
echo ""
echo "  浏览器: Ctrl+Shift+R 强制刷新"
echo "    http://$(hostname -I 2>/dev/null | awk '{print $1}'):8080/lite3_map_live.html"
