# Lite3 建图工作区

MID-360S 激光雷达 → RTAB-Map 3D 建图 → 浏览器可视化 → Nav2 巡逻

---

## 目录

- [一、环境信息](#一环境信息)
- [二、环境准备（每个新终端都要执行）](#二环境准备每个新终端都要执行)
- [三、开机必做（两条命令）](#三开机必做两条命令)
- [四、启动建图](#四启动建图)
- [五、网页操作](#五网页操作)
- [六、导出 PCD](#六导出-pcd)
- [六点五、导出 2D 栅格地图（给 Nav2 用）](#六点五导出-2d-栅格地图给-nav2-用)
- [六点六、启动 Nav2 导航与巡航](#六点六启动-nav2-导航与巡航)
- [六点七、导航链路与关键改动](#六点七导航链路与关键改动)
- [六点八、网页点击导航](#六点八网页点击导航)
- [七、清空数据重新采集](#七清空数据重新采集)
- [八、断点续建（采集一半下次继续）](#八断点续建采集一半下次继续)
- [九、底盘桥（控制狗移动）](#九底盘桥控制狗移动)
- [九点五、姿态控制（站立 / 趴下）](#九点五姿态控制站立--趴下)
- [十、常用诊断命令](#十常用诊断命令)
- [十一、故障排查](#十一故障排查)
  - [雷达卡在 GetFreeIndex，无数据](#雷达卡在-getfreeindex无数据)
  - [地图所有点叠成一团（不随移动展开）](#地图所有点叠成一团不随移动展开)
  - [rtabmap 报 "not part of the same tree"](#rtabmap-报-not-part-of-the-same-tree)
  - [浏览器打不开 / 无法访问](#浏览器打不开--无法访问)
  - [网页一直"连接中"](#网页一直连接中)
  - [点云看不出桌子/物体的形状](#点云看不出桌子物体的形状)
  - [发了 cmd_vel 狗不动](#发了-cmd_vel-狗不动)
  - [狗重启后的恢复步骤](#狗重启后的恢复步骤)
  - [导航目标被莫名取消 / 出现两个 action server](#导航目标被莫名取消--出现两个-action-server)
  - [箭头位置固定偏移 / 定位停在障碍里](#箭头位置固定偏移--定位停在障碍里)
  - [/odom 冻结在某个值不动](#odom-冻结在某个值不动)
  - [导航报 Failed to make progress](#导航报-failed-to-make-progress)
- [十二、目录说明](#十二目录说明)
- [十三、关键参数（slam_3d.launch.py）](#十三关键参数slam_3dlaunchpy)
- [十四、当前状态与后续](#十四当前状态与后续)

---

## 一、环境信息

| 项 | 值 |
|---|---|
| 主机 | Jetson, Ubuntu 22.04, ROS 2 Humble |
| 雷达 | Livox MID-360S（`dev_type=35`），192.168.1.124 |
| 本机网口 | `enP8p1s0` / 192.168.1.55 |
| WiFi | `wlP1p1s0` / 10.15.75.77 |
| 底盘 | Lite3 运动主机 192.168.1.120:43893 |
| 工作区 | `~/lite3_ws` |

---

## 二、环境准备（每个新终端都要执行）

> 首次部署（apt 依赖、第三方仓库、Livox-SDK2 补丁、编译）见 [DEPENDENCIES.md](DEPENDENCIES.md)。

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
```

> 如果遇到 `GLIBCXX_3.4.29` 报错，先执行 `unset LD_LIBRARY_PATH`

---

## 三、开机必做（两条命令）

### 1. 修复雷达广播路由

雷达发现依赖 `255.255.255.255` 走有线网口，重启后会丢失：

```bash
sudo ip route replace 255.255.255.255/32 dev enP8p1s0
```

验证：

```bash
ip route get 255.255.255.255
# 应显示 dev enP8p1s0 src 192.168.1.55
```

> 不修这个，雷达驱动会卡在 `GetFreeIndex` 不出数据。

### 2. 加 `.102` 地址（导航阶段需要）

狗的 `network.toml` 把里程计/状态发往 `192.168.1.102`，本机没有这个地址就拿不到真实 `/odom`：

```bash
sudo ip addr add 192.168.1.102/24 dev enP8p1s0
```

验证：

```bash
ip -4 addr show enP8p1s0 | grep 192.168.1.102
```

> 不加的表现：`/odom` 冻结在一个值、`/chassis/status` 没有数据、导航报 `Failed to make progress`。

---

## 四、启动建图

**终端 1 —— SLAM（雷达 + TF + 里程计 + 建图）**

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch ~/lite3_ws/launch/slam_3d.launch.py
```

**终端 2 —— 实时数据导出**

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 ~/lite3_ws/tools/live_map.py
```

**终端 3 —— 网页服务（必须启动，否则浏览器打不开）**

建图阶段只要看网页，用普通静态服务即可：

```bash
cd /home/sugar
python3 -m http.server 8080 --bind 0.0.0.0
```

> 想在网页地图上**点击导航**，必须改用 `web_goal_server.py`（见 [六点八](#六点八网页点击导航)），它带 `/mapinfo.json`、`/pose`、`/goal` 接口。

> 想让它后台常驻（关掉终端也不停）：
> ```bash
> cd /home/sugar && nohup python3 -m http.server 8080 --bind 0.0.0.0 > /tmp/http_server.log 2>&1 &
> ```

**浏览器打开**

```
http://10.15.75.77:8080/lite3_map_live.html
```

> **⚠️ 电脑必须连同一个 WiFi（10.165.158.x 网段）**。如果用手机热点，手机和电脑都要连这个热点。

---

## 五、网页操作

| 操作 | 功能 |
|---|---|
| 左键拖动 | 平移 |
| 右键拖动 | 环绕旋转（球坐标，不会翻转） |
| 滚轮 | 缩放 |
| M 键 / 按钮 | 点云 ↔ 表面 显示切换 |
| V 键 / 视角按钮 | 第三人称 ↔ 第一人称漫游 切换 |
| 第一人称：WASD | 前后移动 / 左右平移 |
| 第一人称：Q / E | 下降 / 上升 |
| 第一人称：拖动鼠标 | 环顾四周 |
| 第一人称：Shift | 加速移动 |

颜色：蓝 = 低，红 = 高（Z 轴方向）
右下角罗盘：X 红 / Y 绿 / Z 蓝（Z 向上）

---

## 六、导出 PCD

```bash
cd /home/sugar
source /opt/ros/humble/setup.bash && source ~/lite3_ws/install/setup.bash
python3 ~/lite3_ws/tools/save_cloud.py
```

输出：`~/lite3_map.pcd`

下载地址：

```
http://10.15.75.77:8080/lite3_map.pcd
```

用 CloudCompare 打开效果最好。

---

## 六点五、导出 2D 栅格地图（给 Nav2 用）

Nav2 只认 2D 占据栅格，需要把 3D 数据库转成 PGM/YAML。不用写转换脚本，靠 **rtabmap 出栅格 + map_saver 保存**。

**流程**

```
雷达 /livox/lidar → icp_odometry → rtabmap(加载数据库, Grid/3D=false)
                                        → /map (OccupancyGrid)
                                        → map_saver_cli → room.pgm + room.yaml
```

**第 1 步：启动（加载数据库 + 输出 2D 栅格）**

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch ~/lite3_ws/launch/localization_gridmap.launch.py
```

需要**雷达通电**——rtabmap 要有实时点云输入才会持续发布 `/map`。等待日志出现 `WM=829`（节点加载完成），约 40 秒。

**第 2 步：保存（另开终端）**

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
mkdir -p ~/lite3_ws/maps
ros2 run nav2_map_server map_saver_cli -f ~/lite3_ws/maps/room
```

成功输出 `Map saved successfully`，得到：

- `~/lite3_ws/maps/room.pgm` —— 白=可走，黑=障碍，灰=未知
- `~/lite3_ws/maps/room.yaml` —— 分辨率、原点

**查看**

```
http://10.15.75.77:8080/room.pgm
```

（先把 pgm 复制到 `/home/sugar/`：`cp ~/lite3_ws/maps/room.pgm ~/`）

**关键参数**（在 [localization_gridmap.launch.py](file:///home/sugar/lite3_ws/launch/localization_gridmap.launch.py)）

| 参数 | 值 | 说明 |
|---|---|---|
| `Grid/3D` | `'false'` | false = 2D 栅格，true = 3D 点云栅格 |
| `Grid/CellSize` | `'0.05'` | 每格 5cm |
| `Grid/RangeMax` | `'5.0'` | 5 米内激光才算障碍 |
| `Grid/DepthMin~Max` | `'0.3'~'4.5'` | 高度切片：切掉地面和天花板 |
| `Mem/IncrementalMemory` | `'false'` | 只加载不新建 |
| `map_always_update` | `True` | **必须**，否则加载后 local map=0 不输出 |

**踩过的坑**

- `-p Grid/3D:=false` 会报错：ROS 2 命令行不支持参数名带 `/`，必须用 launch 或 YAML
- YAML 里 `subscribe_*` 是 bool，`Grid/*` 是 string，混用会报类型错误
- 不加 `map_always_update` 时，加载数据库后不发布地图
- rtabmap 的 2D 栅格发布在 `/map`（不是 `/grid_map`），`map_saver_cli` 默认就订阅 `/map`
- **验证**：`ros2 topic type /map` 应为 `nav_msgs/msg/OccupancyGrid`

**为什么不用 pcd2pgm**

`pcd2pgm` 是"PCD → PGM"独立工具，也能做。但已有 rtabmap 数据库里带位姿和闭环信息，直接用 rtabmap 更省事；pcd2pgm 适合只有 PCD 文件、没有数据库的情况。

### 离线重新生成 2D 栅格（修复旧图伪影）

RTAB-Map 的 2D 投影有时会留下**大片幽灵障碍**（厚黑斑、重影）。这类错误区域会让 AMCL 的激光匹配"吸"进去，表现为**网页箭头固定偏到某个位置、甚至停在障碍格里**，但狗实际能走到点击位置附近。

不用重新走一圈，可以直接从数据库离线重出一张干净地图：

```bash
mkdir -p ~/gridtest
rtabmap-export --map --output_dir ~/gridtest --output grid_default ~/.ros/rtabmap_3d.db
```

产物：

- `~/gridtest/grid_default.pgm` —— 2D 占据栅格（默认 0.1m 分辨率）
- `~/gridtest/grid_default.yaml` —— 分辨率与原点

可以先转成 PNG 看一眼，和旧图叠加对比，确认外圈墙体是否重合、中间黑斑是否消失（PIL 加载 PGM 后直接放大保存即可）。

**替换与生效**

```bash
cd ~/lite3_ws/maps
cp lite3_grid.pgm lite3_grid_old.pgm
cp lite3_grid.yaml lite3_grid_old.yaml
cp ~/gridtest/grid_default.pgm lite3_grid.pgm
cp ~/gridtest/grid_default.yaml lite3_grid.yaml
sed -i 's/image: grid_default.pgm/image: lite3_grid.pgm/' lite3_grid.yaml
```

然后按顺序：

1. 重启导航 launch（map_server 只在启动时读地图）；
2. 重新定位：
   ```bash
   python3 ~/lite3_ws/tools/global_localize.py
   # global_localize 偶尔 DDS 发现慢，没生效就用：
   python3 ~/lite3_ws/tools/set_initial_pose.py <x> <y> <yaw>
   ```
3. **重启 `web_goal_server.py`**：地图信息（尺寸/分辨率/原点）在服务启动时缓存，不重启网页还是旧图；
4. 浏览器强制刷新（Ctrl+Shift+R）。

> 新旧图在同一个 `map` 坐标系（外圈墙体对齐），所以已有航点坐标不用重选；分辨率变成 0.1m 只是点击精度略降。

**回滚**

```bash
cd ~/lite3_ws/maps
cp lite3_grid_old.pgm lite3_grid.pgm
cp lite3_grid_old.yaml lite3_grid.yaml
```

再重启导航 launch 与网页服务。

---

## 六点六、启动 Nav2 导航与巡航

**前提**

1. `~/lite3_ws/maps/lite3_grid.yaml/pgm` 已生成；
2. 建图进程（rtabmap / icp_odometry）全部停止，避免和导航抢 `/odom`、`map→odom`；
3. **狗已加 `192.168.1.102` 别名**（见下方"状态回传"），否则拿不到真实 `/odom`。

**第 1 步：启动**

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch ~/lite3_ws/launch/nav2_lite3.launch.py
# 不想开 RViz（Jetson 上很吃 CPU）：加 use_rviz:=false
```

会自动启动：Livox、robot_state_publisher（Lite3.urdf）、`/scan_raw` → 斑点滤波 → `/scan`、Nav2（map_server + AMCL + planner + controller）、底盘桥、心跳。

> **关键**：心跳脚本启动 2 秒后会自动发一次 `init`（`0x21010C03`），把狗从遥控/App 模式切到 SDK 控制模式。没有这一步，狗收到速度指令也不会动。

**第 2 步：定位**（另开终端）

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 ~/lite3_ws/tools/global_localize.py
```

用 `/scan` 和地图做全局匹配，自动发 `/initialpose`，输出类似：

```
使用激光点: 87
匹配结果: x=-0.16 y=1.22 yaw=99.0deg 得分=75.8/87
已发布 /initialpose
```

也可以手动指定：`python3 ~/lite3_ws/tools/set_initial_pose.py x y yaw(弧度)`。

> 注意：`nav2_lite3.yaml` 里 `set_initial_pose: True` 且填了固定初始位姿，启动时 AMCL 会先用它；狗被挪动过就用 `global_localize.py` 覆盖。

**第 3 步：巡航**

航点写在 [patrol_waypoints.yaml](file:///home/sugar/lite3_ws/config/patrol_waypoints.yaml)，当前是一组已实测的四点闭环（围绕定位后的实际位置）：

```yaml
waypoints:
  - name: "P1"
    x: -0.20
    y: 5.26
    yaw: 3.1416      # 朝向下一航点
    wait: 2.0        # 到点停留秒数
  - name: "P2"
    x: -1.20
    y: 5.26
    yaw: 1.5708
    wait: 2.0
```

```bash
python3 ~/lite3_ws/tools/patrol.py            # 跑一遍
python3 ~/lite3_ws/tools/patrol.py --loop     # 循环巡逻（来回转圈）
python3 ~/lite3_ws/tools/patrol.py -f xxx.yaml  # 指定航点文件
```

> 航点必须围绕**当前实际位置**设置：先跑 `global_localize.py` 确认 `map` 位姿，否则规划出来的路径会指向错误方向。

后台循环巡逻（脱离终端）：

```bash
setsid -f bash -c 'python3 -u -B ~/lite3_ws/tools/patrol.py --loop > /tmp/patrol_loop.log 2>&1 < /dev/null'
pkill -f "tools/patrol.py"   # 停止
```

**RViz 方式（可选）**

1. 工具栏 **2D Pose Estimate** 标位置；
2. 左下 **Navigation 2** 面板 → **Waypoint / Nav Through Poses Mode**；
3. **Nav2 Goal** 依次点选 → **Start Waypoint Following**。

RViz 里的航点不会保存，重启即丢；长期巡航用 `patrol.py`。

**注意事项**

- `/odom` 只能有一个发布者：用狗腿里程计，不要同时跑 `icp_odometry` / rtabmap localization。
- 狗每次重启都会回到遥控模式，**必须补发 init** 才能用 SDK 控制：重启 launch，或执行「[狗重启后的恢复步骤](#狗重启后的恢复步骤)」里的一条命令。
- 心跳走 `/simple_cmd` → motion_sender → UDP `192.168.1.120:43893`，10Hz。

---

## 六点七、导航链路与关键改动

```
/livox/lidar (点云)
   └─ pointcloud_to_laserscan (高度切片 0.20~1.00m) ─→ /scan_raw
        └─ scan_filter.py (斑点滤波) ─→ /scan ─→ AMCL / costmap
Lite3.urdf ─ robot_state_publisher ─→ base_link→TORSO→livox_frame 等静态 TF
狗腿里程计 ─ motion_receiver ─→ /odom + odom→base_link
AMCL ─→ map→odom；Nav2 规划/控制 ─→ /cmd_vel → motion_sender → 狗
heartbeat.py ─→ init(0x21010C03) 一次 + 心跳(0x21040001) 10Hz
```

**1. Nav2 参数换成 Lite3 专用**（[config/nav2_lite3.yaml](file:///home/sugar/lite3_ws/config/nav2_lite3.yaml)）

| 参数 | 值 | 说明 |
|---|---|---|
| `footprint` | `[[0.34,0.23],[0.34,-0.23],[-0.34,-0.23],[-0.34,0.23]]` | 真实车体 68×46cm，替代圆形 0.35 |
| `footprint_padding` | 0.05 | 安全裕度 |
| `controller_frequency` | 5.0 | Jetson 上 20Hz 跑不动 |
| `max_vel_x` / `max_vel_theta` | 0.3 / 0.6 | 速度上限 |
| `vtheta_samples` / `sim_time` | 72 / 3.0 | DWB 采样与预测时域 |
| `required_movement_radius` / `movement_time_allowance` | 0.1 / 30s | 不再 10 秒没挪动就中止 |
| `progress_checker` | 0.1m / 30s | 更宽容 |
| `update_min_d/a` | 0.05 | 降低 AMCL CPU |
| `laser_max_range` | -1.0 | 用雷达真实量程 |
| local costmap | `obstacle_layer` + `inf_is_valid: true`，3.5m/5m | 更轻，且能正确清除假障碍 |
| global costmap | `inflation_radius: 2.0` | 规划远离墙 |
| planner 频率 | 5.0 | 配合 CPU |

**2. 激光斑点滤波**（[tools/scan_filter.py](file:///home/sugar/lite3_ws/tools/scan_filter.py)）

`pointcloud_to_laserscan` 输出改到 `/scan_raw`，滤波后再发 `/scan`。算法来自 Robonix：某角度距离和左右各 2 个邻域差 > 0.2m 就置 `inf`，配合 costmap 的 `inf_is_valid: true` 自动清除——去掉扫到狗腿/机身造成的假墙。

**3. URDF 机器人模型**

复制官方 [urdf/Lite3.urdf](file:///home/sugar/lite3_ws/urdf/Lite3.urdf)，用 `robot_state_publisher` 替代原来的静态 TF。URDF 里 livox 外参正好是 `0.045 0 0.10`，与实测一致。

**4. 巡航工具**

| 文件 | 作用 |
|---|---|
| [tools/patrol.py](file:///home/sugar/lite3_ws/tools/patrol.py) | 顺序导航航点，支持 `--loop`、到点停留 |
| [config/patrol_waypoints.yaml](file:///home/sugar/lite3_ws/config/patrol_waypoints.yaml) | 航点配置 |
| [tools/global_localize.py](file:///home/sugar/lite3_ws/tools/global_localize.py) | 激光↔地图匹配，自动发 `/initialpose` |
| [tools/set_initial_pose.py](file:///home/sugar/lite3_ws/tools/set_initial_pose.py) | 手动设初始位姿 |
| [tools/heartbeat.py](file:///home/sugar/lite3_ws/tools/heartbeat.py) | init + 心跳 |

**5. 已实测通过**

- Nav2 全套 `Managed nodes are active`
- TF：`map→odom`（AMCL）、`odom→base_link`（狗腿）、`base_link→TORSO→livox_frame`（URDF）
- 控制器直接 `/follow_path` 输出 237 条 `/cmd_vel`（vx=0.26）
- `patrol.py` 导航后狗实际前进 0.34m 并停住（odom 验证）
- 四点闭环巡逻跑完一轮：4 个航点依次 `到达`，总位移约 4m，`--loop` 可循环
- 网页点击地图发目标，`navigate_to_pose` 返回 SUCCEEDED，狗实际移动约 1m 到点

---

## 六点八、网页点击导航

在右上角点云页面的**右下角小地图**上点一下，狗就自己导航到该点。

**前提**：Nav2 已启动（[六点六](#六点六启动-nav2-导航与巡航)），且网页服务用 [tools/web_goal_server.py](file:///home/sugar/lite3_ws/tools/web_goal_server.py) 启动（替代 `python3 -m http.server`）。

**启动网页服务**（先 source ROS 环境）：

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
python3 ~/lite3_ws/tools/web_goal_server.py
```

后台常驻（脱离终端，退出不失效）：

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
setsid -f bash -c 'python3 -u -B ~/lite3_ws/tools/web_goal_server.py > /tmp/web_goal_server.log 2>&1 < /dev/null'
```

浏览器打开 `http://10.15.75.77:8080/lite3_map_live.html`：

- 右下角显示 2D 栅格地图，青色三角=狗当前位置和朝向；
- 单击地图任意**白色（空闲）**区域 → 发 `NavigateToPose` 目标，狗自己走过去；
- 小地图上方提示会显示 `已发送 x, y` / `succeeded` 等状态。

**网页选点循环巡逻**

1. 点「巡逻选点：关」切换为 **开**；
2. 在小地图上依次点选若干航点（橙色编号圆点，按顺序连线）；
3. 点「开始巡逻」→ 狗按 1→2→3…顺序循环走，到点停 1.5 秒；
4. 「停止」随时取消当前目标并结束巡逻；「清空」删除已选航点。

**紧急停止**：点左上角红色「■ 紧急停止」，会立即取消当前导航目标/巡逻，并以 20Hz 连续发送零速度持续 1.5 秒，狗马上停住。停止后想继续，重新点地图或重新开始巡逻即可。

> 单点导航和巡逻互斥：开始巡逻会取消正在执行的单点目标，反之亦然。

**接口**（可单独调试）

```bash
curl -s http://127.0.0.1:8080/mapinfo.json      # 地图尺寸/分辨率/原点
curl -s http://127.0.0.1:8080/pose              # 当前位姿 {x,y,yaw}
curl -s http://127.0.0.1:8080/patrol            # 巡逻状态
curl -X POST -H 'Content-Type: application/json' \
     -d '{"x":0.66,"y":1.46}' http://127.0.0.1:8080/goal   # 单点目标
curl -X POST -H 'Content-Type: application/json' \
     -d '{"points":[{"x":0.9,"y":0.9},{"x":-0.1,"y":1.9}],"loop":true,"dwell":1.5}' \
     http://127.0.0.1:8080/patrol                     # 开始循环巡逻
curl -X POST http://127.0.0.1:8080/patrol/stop        # 停止巡逻
curl -X POST http://127.0.0.1:8080/stop               # 紧急停止
```

| 接口 | 说明 |
|---|---|
| `GET /mapinfo.json` | 读 `maps/lite3_grid.yaml` + PGM 头，给前端做像素→世界坐标换算 |
| `GET /pose` | 查 TF `map→base_link`（不是 `/amcl_pose`，狗静止时 AMCL 不发该话题） |
| `POST /goal` | 解析 `{x,y}`，以 `yaw=0` 发 `navigate_to_pose` |
| `POST /patrol` | `{points:[{x,y}...], loop, dwell}`，按顺序循环导航 |
| `POST /patrol/stop` | 取消当前目标并停止巡逻 |
| `POST /stop` | 紧急停止：取消目标/巡逻 + 20Hz 零速度持续 1.5s |
| `GET /patrol` | `{active,index,total,loop,mode,status}` |

**坐标换算**：`x = origin_x + (col+0.5)*res`，`y = origin_y + (height-1-row+0.5)*res`（PGM 第 0 行是最大 y，要翻转）。

> 注意：网页服务必须是 `web_goal_server.py`，用普通 `http.server` 时页面能看但点击无反应（没有 `/goal` 接口）。
>
> 换过地图（`maps/lite3_grid.*`）后必须**重启 `web_goal_server.py`**，因为地图尺寸/分辨率/原点是在服务启动时读取并缓存的；只刷新浏览器不够。

---

## 七、清空数据重新采集

**顺序不能错：先停进程，再删文件。**

```bash
# 1. 停进程
pkill -9 -f slam_3d.launch.py
pkill -9 -f livox_ros_driver2_node
pkill -9 -f rtabmap
pkill -9 -f live_map.py
sleep 2

# 2. 删文件
rm -f ~/.ros/rtabmap_3d.db* ~/live_map.json ~/lite3_map.pcd

# 3. 确认
ps -eo pid,cmd | grep -E "livox|rtabmap" | grep -v grep
ls ~/.ros/rtabmap_3d.db ~/live_map.json 2>&1
```

> 漏删 `live_map.json`，网页会继续显示旧数据。

---

## 八、断点续建（采集一半下次继续）

**核心：不要删数据库。**

```bash
# 本次结束：只停进程
pkill -f slam_3d.launch.py
pkill -f live_map.py

# 下次开始：同样的启动命令即可
```

**续建成功的条件：**

1. 机器人放回**上次停下的位置**
2. 朝向和上次一致
3. 静止 10 秒，等它重定位
4. 日志出现 `Loaded N nodes`

**建议每次告一段落就备份：**

```bash
cp ~/.ros/rtabmap_3d.db ~/rtabmap_backup_$(date +%H%M).db
```

---

## 九、底盘桥（控制狗移动）

**终端 1 —— 底盘桥**

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch transfer transfer_launch.py
```

**终端 2 —— 键盘遥控**

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.25 -p turn:=0.4
```

**终端 3 —— 心跳 + init（必须）**

```bash
python3 ~/lite3_ws/tools/heartbeat.py
```

> 没有心跳，狗忽略速度；没有 `init`（`0x21010C03`），狗处于遥控/App 模式，同样不动。
> `heartbeat.py` 启动 2 秒后会自动发一次 init，之后 10Hz 心跳。

按键：`i` 前进 / `,` 后退 / `j` 左转 / `l` 右转 / `k` 停止

**底盘桥提供的话题**

| 话题 | 内容 |
|---|---|
| `/cmd_vel` | 订阅（Twist） |
| `/simple_cmd` | 订阅（心跳/init 等简单指令） |
| `/odom` | 腿部里程计 |
| `/imu/data` | IMU |
| `/joint_states` | 关节状态 |
| `/chassis/status` | 电量、姿态、步态（需要 `.102` 别名） |

> 注意：狗的 `/odom` 和 icp_odometry 的 `/odom` 同名，同时发布会冲突导致地图叠团。用狗时需二选一。

**状态回传（`.102` 别名）**

狗的 `network.toml` 把状态发往 `192.168.1.102`。本机没这个地址时，`/chassis/status` 缺失、`/odom` 冻结，导航会因"没有前进"而中止。每次开机执行：

```bash
sudo ip addr add 192.168.1.102/24 dev enP8p1s0
```

---

## 九点五、姿态控制（站立 / 趴下）

协议来自 Robonix 的 Lite3 运动原语（[hardware.py](file:///home/sugar/robonix-deployments/lite3/rbnx-boot/cache/primitive-deep_robotics-lite3_quadruped/lite3_quadruped/backends/hardware.py)）：

| 指令 | 码值 | 说明 |
|---|---|---|
| 姿态切换 | `0x21010202` | 站立 ↔ 趴下，**同一个包，发一次切一次** |
| init | `0x21010C03` | 切到 SDK 控制模式 |
| 心跳 | `0x21040001` | 10Hz，停了狗会自动趴下 |

```bash
cd ~/lite3_ws
source /opt/ros/humble/setup.bash && source install/setup.bash

python3 tools/posture.py --status        # 只读状态（需要 /chassis/status）
python3 tools/posture.py stand --hold    # 趴着 -> 站立，并保持心跳（Ctrl-C 结束）
python3 tools/posture.py lie             # 站着 -> 趴下
```

**关键点**

- `stand` 和 `lie` 发的是**同一个切换指令**。下发前必须确认狗当前姿态，否则会把站着的狗放倒。脚本会打印 `basic_state` 并留 3 秒倒计时，`--force` 可跳过。
- 狗在 SDK 模式下**必须持续收到 10Hz 心跳**，心跳一停就会自动趴下（这就是"刚站起来又趴下"的原因）。单独测试姿态时加 `--hold`，或者常驻运行 `tools/heartbeat.py`。跑导航栈时 launch 里已经带心跳，不需要额外加。
- 姿态控制走 UDP `192.168.1.120:43893`，不依赖导航栈；但读状态需要 `.102` 别名和 `transfer` 节点。

---

## 十、常用诊断命令

```bash
# 点云频率（应 ~10Hz）
ros2 topic hz /livox/lidar

# 里程计频率
ros2 topic hz /odom

# 谁是 /odom 发布者（应为 1 个）
ros2 topic info /odom -v | grep -E "Publisher count|Node name"

# 节点列表（启动前检查是否有残留）
ros2 node list | grep -E "livox|rtabmap|icp"

# 地图点云（RTAB-Map 发在根命名空间）
ros2 topic echo /cloud_map --qos-durability transient_local --once --field width

# 数据库大小（在变大说明在写）
ls -lh ~/.ros/rtabmap_3d.db

# 磁盘空间
df -h /home/sugar
```

---

## 十一、故障排查

### 雷达卡在 GetFreeIndex，无数据

```bash
# 1. 检查路由
ip route get 255.255.255.255
# 必须是 dev enP8p1s0

# 2. 修复
sudo ip route replace 255.255.255.255/32 dev enP8p1s0

# 3. 确认 56000 端口只有一个驱动
ss -uan | grep 56000
```

### 地图所有点叠成一团（不随移动展开）

**原因**：两个节点同时发 `/odom` 和 TF。

```bash
ros2 topic info /odom -v | grep "Publisher count"
# 必须是 1

# 如果是 2，停掉其中一个
pkill -f icp_odometry        # 用狗时
# 或启动 transfer 时加 TRANSFER_PUBLISH_ODOM_TF=false
```

### rtabmap 报 "not part of the same tree"

缺少 `odom → base_link` TF。检查：

```bash
ros2 topic echo /tf --once | grep -E "frame_id|child_frame_id"
```

必须有 `odom → base_link`。没有的话，要么 transfer 没收到狗的数据，要么 icp_odometry 没启动。

### 浏览器打不开 / 无法访问

**最常见原因：8080 服务没启动**（Jetson 重启后进程会消失）。

```bash
# 1. 检查是否在监听
ss -tlnp | grep 8080

# 2. 如果没有任何输出，说明服务没跑，启动它
cd /home/sugar
nohup python3 -m http.server 8080 --bind 0.0.0.0 > /tmp/http_server.log 2>&1 &

# 3. 验证本机可达
curl -I http://localhost:8080/lite3_map_live.html
# 应返回 HTTP/1.0 200 OK
```

**其他排查：**

| 现象 | 原因 |
|---|---|
| 本机能开、电脑不能开 | 电脑不在同一 WiFi；或防火墙拦截 |
| 返回 404 | 文件不在 `~/` 目录；或 URL 路径拼错 |
| 返回 200 但页面空白 | `live_map.json` 没生成，需要跑 `live_map.py` |
| 页面转圈"等待数据" | SLAM 没跑，`/cloud_map` 没有数据 |

### 网页一直"连接中"

页面已改为零依赖（不需要 CDN），如果仍卡住：

```bash
# 检查 HTTP 服务
curl -I http://localhost:8080/lite3_map_live.html

# 检查 json 是否在生成
ls -lh ~/live_map.json

# 浏览器强制刷新
Ctrl + Shift + R
```

### 点云看不出桌子/物体的形状

雷达垂直 FOV 是 **-7° ~ +52°**，下视能力很弱：

- 雷达高度 0.45m 时，只能扫到 3 米外的地面
- 站在桌子**下方**扫不到桌面顶部
- 解决：**移出 3~5 米**、围绕物体走一圈、或抬高雷达

### 发了 cmd_vel 狗不动

`/cmd_vel` 有数据、motion_sender 日志显示已发送，但狗不走。按顺序查：

1. **狗是否在 SDK 模式**——最常见。狗重启/掉电后 `/odom` 会被清零（接近 `0,0`），回到遥控/App 模式；`heartbeat.py` 只在启动后 2 秒发一次 `init`，不会自动补发。补一条 init 即可（不用重启导航栈）：
   ```bash
   source /opt/ros/humble/setup.bash && source ~/lite3_ws/install/setup.bash
   ros2 topic pub --once /simple_cmd transfer_interfaces/msg/MotionSimpleCMD \
     "{cmd_code: 553716739, size: 0, type: 0}"
   ```
   `553716739` 即 `0x21010C03`。也可以重启导航 launch，或单独跑 `heartbeat.py`（启动 2 秒后自动发 init）。
   ```bash
   python3 ~/lite3_ws/tools/heartbeat.py     # 启动 2 秒后自动发 0x21010C03
   ```
   或手动发一条：
   ```bash
   python3 - <<'EOF'
   import socket, struct
   socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(
       struct.pack('<III', 0x21010C03, 0, 0), ('192.168.1.120', 43893))
   EOF
   ```
2. **手机 App 是否连着狗**——App 占用控制权时 SDK 指令被忽略，完全退出 App。
3. **心跳是否在跑**：`ros2 topic hz /simple_cmd` 应约 10Hz。
4. **电量是否过低**：低电量能通信但不走路（看 `/chassis/status` 的 `battery_level`）。

验证：补 init 后点一次地图目标，看 `/odom` 是否变化、日志是否出现 `Reached the goal!`。

> 狗重启后除了补 init，还要**重新设置初始位姿**（AMCL 的 `map→odom` 已失效），否则网页位置会停在重启前的旧值。见下方「狗重启后的恢复步骤」。

### 狗重启后的恢复步骤

狗重启/掉电后按顺序做（不用重启整个导航栈）：

```bash
# 1. 补 init，切回 SDK 控制模式
source /opt/ros/humble/setup.bash && source ~/lite3_ws/install/setup.bash
ros2 topic pub --once /simple_cmd transfer_interfaces/msg/MotionSimpleCMD \
  "{cmd_code: 553716739, size: 0, type: 0}"

# 2. 按狗的实际位置重新定位（x y yaw 弧度）
python3 ~/lite3_ws/tools/set_initial_pose.py <x> <y> <yaw>

# 3. 刷新网页，确认青色箭头回到狗的实际位置
```

判断狗是否重启过：`/odom` 会归零。

```bash
ros2 topic echo /odom --once --field pose.pose.position
```

> 网页显示的位置来自 AMCL 的 `map→base_link`，狗静止时 AMCL 不更新（`update_min_d/update_min_a` 门限），所以重启后会一直显示旧值，必须手动重新定位。

### 导航目标被莫名取消 / 出现两个 action server

`ros2 action info /navigate_to_pose` 如果显示 2 个 action server，通常是导航栈被启动了两次（或旧进程没退干净）。表现为目标刚发就被 `Aborting handle`。

处理：停干净后只启动一次。

```bash
pkill -9 -f nav2_lite3.launch.py
sleep 5
pgrep -af "component_container|nav2_container" || echo "已清理"
```

然后再正常启动 `nav2_lite3.launch.py`，并补 init、重新定位。

### /odom 冻结在某个值不动

狗的 `network.toml` 把状态发往 `192.168.1.102`，本机没这个地址就收不到：

```bash
ip -4 addr show enP8p1s0 | grep 192.168.1.102
# 没有就加：
sudo ip addr add 192.168.1.102/24 dev enP8p1s0
```

加了之后 `/odom` 应立即恢复更新，`/chassis/status` 也会出现。

### 导航报 Failed to make progress

控制器在 30 秒内没检测到位移就中止。常见原因：

- `/odom` 冻结（见上一条），行为树认为狗没动；
- 狗没走（init 未发、App 占用、电量低）；
- 目标点被障碍物膨胀层覆盖（`inflation_radius: 2.0` 较大，贴墙目标会被拒绝）。

先用 `python3 ~/lite3_ws/tools/patrol.py --file /tmp/wp_test3.yaml` 发一个 0.5m 的近目标验证。

### 箭头位置固定偏移 / 定位停在障碍里

网页箭头读的是 AMCL 的 `map→base_link`，它偏了说明**定位被地图误导**。先确认是不是地图本身有问题：

1. 用当前位姿查地图灰度：箭头落点如果是**黑色障碍**，定位基本可以判定是错的；
2. 用激光和地图做匹配打分：如果当前位姿得分不高（<0.6），但全局搜索在别处能找到更高分，说明 AMCL 卡在了错误区域。

常见根因是 RTAB-Map 投影出**大片幽灵障碍**，AMCL 的似然场被吸进去。处理办法是离线重出一张干净地图，见 [离线重新生成 2D 栅格](#离线重新生成-2d-栅格修复旧图伪影)。

如果换图后仍偏移，再检查：

- 狗是否被搬动/重启过（`/odom` 归零），需要重新 `set_initial_pose.py`；
- 手机 App 是否连着（会抢占控制、重置状态）；
- 初始位姿 yaw 是否填错（朝向错了，激光匹配也会持续偏移）。

---

## 十二、目录说明

```
~/lite3_ws/
├── launch/
│   ├── slam_3d.launch.py            # 建图 launch
│   ├── localization_gridmap.launch.py  # 数据库导出 2D 栅格
│   └── nav2_lite3.launch.py         # 导航 + 巡航 launch
├── config/
│   ├── nav2_lite3.yaml              # Lite3 专用 Nav2 参数
│   ├── gridmap_export.yaml          # 栅格导出参数
│   └── patrol_waypoints.yaml        # 巡航航点
├── tools/
│   ├── live_map.py                  # /cloud_map → live_map.json
│   ├── save_cloud.py                # /cloud_map → lite3_map.pcd
│   ├── db_to_grid.py                # 数据库 → 2D 栅格（垂直贯穿度）
│   ├── export_db_pcd.py             # 数据库 → PCD
│   ├── scan_filter.py               # /scan_raw → /scan 斑点滤波
│   ├── heartbeat.py                 # init + 心跳
│   ├── patrol.py                    # 航点巡航
│   ├── global_localize.py           # 激光↔地图匹配定位
│   ├── set_initial_pose.py          # 手动设初始位姿
│   └── reset_map.sh                 # 清空数据脚本
├── urdf/Lite3.urdf                  # 机器人模型（TF）
├── maps/                            # PGM / YAML / 预览图
├── src/
│   ├── Livox-SDK2/                  # 已改单 socket 收广播
│   ├── livox_ros_driver2/           # 雷达驱动
│   ├── transfer/                    # Lite3 底盘桥（官方）
│   ├── transfer_interfaces/         # 底盘消息定义
│   └── FAST_LIO/                    # 备用：IMU 紧耦合里程计
├── ~/lite3_map_live.html            # 网页查看器
└── ~/.ros/rtabmap_3d.db             # SLAM 数据库（地图本体）
```

---

## 十三、关键参数（`slam_3d.launch.py`）

| 参数 | 值 | 作用 |
|---|---|---|
| `Grid/CellSize` | 0.1 | 栅格分辨率 10cm |
| `RGBD/LinearUpdate` | 0.3 | 位移 30cm 才建新节点 |
| `RGBD/AngularUpdate` | 0.3 | 转向 30° 才建新节点 |
| `Mem/IncrementalMemory` | true | 增量建图（边走边建） |
| `Odom/ResetCountdown` | 1 | ICP 失败立即重置 |
| `tf_tolerance` | 0.5 | 放宽 TF 等待，减少警告 |

---

## 十四、当前状态与后续

**已完成并实测**

| 能力 | 状态 |
|---|---|
| 雷达驱动（MID-360s） | ✅ |
| 建图（RTAB-Map 3D） | ✅ |
| 网页实时可视化 / PCD 导出 | ✅ |
| 2D 栅格导出（自写 `db_to_grid.py`） | ✅ |
| Nav2 定位（AMCL + 2D 栅格） | ✅ 静止位姿稳定 |
| Nav2 规划 | ✅ `/compute_path_to_pose` SUCCEEDED |
| 控制器输出 `/cmd_vel` | ✅ 20Hz，vx=0.26 |
| 狗实际行走（init + 心跳） | ✅ 实测前进 0.34m 到点停住 |
| 航点巡航脚本 | ✅ `patrol.py` |
| 网页点击导航 / 紧急停止 | ✅ `web_goal_server.py` |
| 网页选点循环巡逻 | ✅ |
| 姿态控制（站立 / 趴下） | ✅ `tools/posture.py` |
| 2D 地图离线重生成 | ✅ `rtabmap-export` |

**后续可做**

1. 航点填成房间真实点位，跑通完整一圈（含 `--loop`）。
2. 到点动作：接 Orbbec 相机拍照（可参考 Robonix `primitive-orbbec-camera` 的启动参数）。
3. `.102` 别名做成开机自启，避免每次手动加。
4. 地图仍有约 40% 未知区域（0.1m 分辨率，21×30m），建议单次小范围慢速采集后重出栅格。
5. 可选：接 Robonix 的 frontier 探索（`skill-explore`），让狗自动走完整个屋子再出图。

参考仓库：

- `DeepRoboticsLab/deep-robotics-msg` —— 消息定义
- `DeepRoboticsLab/deep_robotics_model` —— URDF
- `TransformBrino/goai2026-s10-patrol` —— 巡逻架构参考
