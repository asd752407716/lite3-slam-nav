# 依赖说明

本仓库只包含**自己写的代码**（launch / config / tools / urdf / maps）。
第三方源码、编译产物、数据库都没有上传，需要按本文档自行准备。

- 目标平台：Jetson (aarch64) / Ubuntu 22.04 / ROS 2 Humble
- 工作区：`~/lite3_ws`

---

## 一、系统与工具

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  build-essential cmake git \
  libeigen3-dev libpcap-dev
```

## 二、ROS 2 依赖包

```bash
sudo apt install -y \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-pointcloud-to-laserscan \
  ros-humble-rtabmap-ros \
  ros-humble-robot-state-publisher \
  ros-humble-teleop-twist-keyboard \
  ros-humble-rviz2 \
  ros-humble-tf2-ros
```

| 包 | 用途 |
|---|---|
| `nav2_bringup` | AMCL、planner、controller、bt_navigator |
| `pointcloud_to_laserscan` | 3D 点云 → 2D 激光 |
| `rtabmap_ros` | 3D 建图与数据库 |
| `robot_state_publisher` | 加载 `urdf/Lite3.urdf` 发 TF |
| `teleop_twist_keyboard` | 键盘遥控调试 |

---

## 三、第三方 ROS 包（放入 `src/`）

| 目录 | 上游仓库 | 本机提交 |
|---|---|---|
| `src/Livox-SDK2` | https://github.com/Livox-SDK/Livox-SDK2.git | `c0796f0`（**有本地修改，见第四节**） |
| `src/livox_ros_driver2` | https://github.com/Livox-SDK/livox_ros_driver2.git | `2144554` |
| `src/FAST_LIO` | https://github.com/hku-mars/FAST_LIO.git | `cc3c9e8`（备用，当前流程未使用） |
| `src/OrbbecSDK_ROS2` | https://github.com/orbbec/OrbbecSDK_ROS2.git | `ffba347c`（相机，当前流程未使用） |
| `src/transfer` | Lite3 官方 SDK 随货提供，无公开仓库 | — |
| `src/transfer_interfaces` | 同上 | — |

拉取示例：

```bash
cd ~/lite3_ws/src
git clone https://github.com/Livox-SDK/Livox-SDK2.git
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
```

> `transfer` / `transfer_interfaces` 是 DeepRobotics Lite3 的 ROS 2 桥接包（`/cmd_vel` → UDP 43893，狗状态 → `/odom`），
> 需要从随机附带的 SDK 包中拷贝到 `src/`。

---

## 四、Livox-SDK2 必须打的补丁

**问题**：原版 Livox SDK 在绑定 UDP 56000 时会绑定到指定网卡 IP，而雷达的广播回包目的地址是 `255.255.255.255`，被内核直接丢弃，表现为驱动一直卡在 `GetFreeIndex`、没有点云。

**改动**：`sdk_core/base/network/unix/network_util.cpp`

当 `netif` 为空时绑定 `INADDR_ANY`：

```cpp
  servaddr.sin_family    = AF_INET; // IPv4
  if (netif.empty()) {
    servaddr.sin_addr.s_addr = INADDR_ANY;
  } else {
    if (!multicast_ip.empty()) {
      servaddr.sin_addr.s_addr = inet_addr(multicast_ip.c_str());
    } else {
      servaddr.sin_addr.s_addr = inet_addr(netif.c_str());
    }
  }
```

同时**只能有一个进程监听 56000 端口**（多个驱动实例会互相抢包）。

另外雷达配置里段名必须是 `Mid360s`（不是 `MID360`），`dev_type` 为 `35`：

```json
{
  "Mid360s": {
    "lidar_configs": [
      { "ip": "192.168.1.124", "pcl_data_type": 1, "pattern_mode": 0, "extrinsic_parameter": ... }
    ]
  }
}
```

---

## 五、编译

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`livox_ros_driver2` 若用其自带脚本编译：

```bash
cd ~/lite3_ws/src/livox_ros_driver2
./build.sh humble
```

---

## 六、运行前的三项环境准备

```bash
# 1. 雷达广播路由（重启会丢）
sudo ip route replace 255.255.255.255/32 dev enP8p1s0

# 2. 狗的状态回传地址（导航阶段必须）
sudo ip addr add 192.168.1.102/24 dev enP8p1s0

# 3. 狗切到 SDK 控制模式（每次狗重启后都要）
python3 ~/lite3_ws/tools/heartbeat.py   # 启动 2 秒后自动发 init 0x21010C03
```

详细的使用流程见 [README.md](README.md)。

---

## 七、网络拓扑

| 设备 | 地址 | 说明 |
|---|---|---|
| 本机有线口 `enP8p1s0` | 192.168.1.55 | 同时挂 `192.168.1.102` 别名 |
| 激光雷达 MID-360s | 192.168.1.124 | UDP 56000 |
| Lite3 运动主机 | 192.168.1.120 | UDP 43893（控制）/ 43897（状态） |
