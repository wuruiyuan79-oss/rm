# 雲笈 RM2027 视觉组考核（自瞄组 / 导航组）

本仓库包含两个方向的考核代码，二者可任选其一：

- **自瞄组**：`auto_aim/`（C++17 + OpenCV），下文「自瞄组」节
- **导航组**：`src/rm2027_nav/`（ROS 2 Humble），下文「导航组」节

提交仓库：<https://github.com/wuruiyuan79-oss/rm>

---

# 自瞄组

代码位于 `auto_aim/`，完整说明见 [auto_aim/README.md](auto_aim/README.md)。

## 依赖

- Ubuntu 22.04
- C++17（g++ 11）
- CMake ≥ 3.16
- OpenCV 4.x：`sudo apt install -y libopencv-dev cmake build-essential`

## 编译

```bash
cd auto_aim
cmake -B build -S .
cmake --build build -j
```

## 编译产物

| 任务 | 可执行文件 |
| --- | --- |
| 任务一：装甲板识别（绿色四边形框 + red/blue） | `auto_aim/build/auto_aim` |
| 任务二：PnP 解算显示 + 0.1 s 预测点 | `auto_aim/build/auto_aim` |

## 运行

```bash
./build/auto_aim <测试视频路径> [选项]
```

| 选项 | 说明 |
| --- | --- |
| `--flip-v` | 输入画面垂直翻转（视频名带 flipV 时可加） |
| `--save <路径>` | 另存带标注的视频 |
| `--no-display` | 不弹窗 |
| `--template <路径>` | 自定义数字 3 模板（默认 `assets/template3.png`） |

示例：

```bash
./build/auto_aim ~/rm2027_auto_aim_data/red3_near_flipV.avi
```

## 完成情况

| 考核任务 | 实现 |
| --- | --- |
| 任务一：识别 RMU2026 3 号小装甲板 | 白色高亮核心 + HSV 灯条检测、灯条配对、透视矫正后用数字 3 模板校验；在 640×640 视频中绘制**绿色空心四边形**（四角点为左右灯条外侧四角） |
| 任务一：红蓝分辨 | 统计灯条周围 9 px 环内红/蓝像素占比，显示 `red` / `blue` |
| 任务二：PnP 解算并显示 | 板面 13.5 cm × 5.6 cm，`fx=fy=1739`、`cx=cy=320`、畸变 0；`solvePnPGeneric(SOLVEPNP_IPPE)` 选与上一帧连续的解，显示 `tvec`、`rvec`、欧拉角与重投影误差 |
| 任务二：预测 0.1 s 后中心 | 由 PnP 位置序列平滑估计 3D 速度，`p + v×0.1` 投影回图像，画**红色空心圆** |

## 验证

Ubuntu 22.04.5 + OpenCV 4.5.4，无界面模式跑完整视频：

| 视频 | 总帧数 | 检测到装甲板帧数 | 其中数字 3 匹配 |
| --- | --- | --- | --- |
| red3_near_flipV.avi | 3196 | 2766 | 2677 |
| blue3_near_flipV.avi | 2128 | 2084 | 2002 |

示例（`auto_aim/docs/`）：

![red sample](auto_aim/docs/sample_red.jpg)
![blue sample](auto_aim/docs/sample_blue.jpg)

---

# 导航组

本项目为 RMUL2027 视觉组导航组考核的个人提交工程。使用 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11 和 Navigation2，在官方 `RMUL2027_3v3_map` 上完成了机器人仿真、地图加载、程序设置初始位姿、单点导航和路点导航。


## 完成情况

| 考核任务 | 实现 | 启动文件 |
| --- | --- | --- |
| 任务一：创建机器人并操控 | 差速驱动机器人，含左右驱动轮、前后万向轮、360° 激光雷达；`teleop_twist_keyboard` 可遥控 | `task1_sim.launch.py` |
| 任务一：更换为官方地图 | 随仓库携带 `RMUL2027_3v3_map` 的 yaml/pgm/world 与模型，使用 map_server 加载 | `task1_sim.launch.py` |
| 任务二：程序设置推荐初始位姿 | mission node 发布 `/initialpose`，通过 `BasicNavigator.setInitialPose()` 等待 AMCL 收到位姿后再导航；无需手动 2D Pose Estimate | `task2_nav.launch.py` |
| 任务二：程序调用单点导航 | `BasicNavigator.goToPose()`（NavigateToPose action），默认目标 `(6.20, 5.80)` | `task2_nav.launch.py` |
| 任务二：程序调用路点导航 | `BasicNavigator.followWaypoints()`（FollowWaypoints action），默认 3 个路点 | `task2_nav.launch.py` |

## 环境与依赖

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11
- Navigation2 1.1.x
- Python 3.10

在已经配置好的 ROS 2 Humble 环境中，安装本项目需要的包：

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-nav2-simple-commander \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-plugins \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-teleop-twist-keyboard \
  python3-colcon-common-extensions
```

如果虚拟机还没有 ROS 2 apt 源，请先按 ROS 官方说明添加 `ros-humble` 源。本项目在 Ubuntu 22.04.5 + ROS 2 Humble 下验证。

## 编译

本仓库本身就是一个完整的 ROS 2 工作空间（仓库根目录包含 `src/rm2027_nav`）。克隆后直接编译：

```bash
git clone https://github.com/wuruiyuan79-oss/rm.git ~/rm2027_nav_ws
cd ~/rm2027_nav_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

每个新终端都需要同时 source 系统 ROS 2 和工作空间：

```bash
source /opt/ros/humble/setup.bash
source ~/rm2027_nav_ws/install/setup.bash
```

## 任务一：启动仿真、机器人和官方地图

在第一个终端：

```bash
source /opt/ros/humble/setup.bash
source ~/rm2027_nav_ws/install/setup.bash
ros2 launch rm2027_nav task1_sim.launch.py
```

默认会启动：

- Gazebo Classic 11（`gzserver` + `gzclient`）
- 机器人 URDF（`rm2027_bot`）
- 官方 world 与模型：`RMUL2027_3v3_map.world`
- `map_server`，加载 `RMUL2027_3v3_map.yaml`
- RViz2（`rviz/nav2_view.rviz`）

在第二个终端启动遥控：

```bash
source /opt/ros/humble/setup.bash
source ~/rm2027_nav_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

用键盘的 `i/j/k/l` 等按键控制机器人，确认机器人在 Gazebo 和 RViz 中移动。RViz 中默认显示机器人模型、TF、激光扫描、地图和代价地图。

如果只想在服务器或 SSH 终端中做无界面验证：

```bash
ros2 launch rm2027_nav task1_sim.launch.py use_gui:=false use_rviz:=false
```

## 任务二：自动初始位姿、单点导航和路点导航

先关闭已经运行的任务一，再启动任务二（任务二会自动包含任务一，不需要重复启动仿真）：

```bash
source /opt/ros/humble/setup.bash
source ~/rm2027_nav_ws/install/setup.bash
ros2 launch rm2027_nav task2_nav.launch.py
```

`task2_nav.launch.py` 会按顺序执行：

1. 启动仿真、机器人、官方地图、RViz；
2. 启动 AMCL、Nav2 navigation stack 和 `mission_node.py`；
3. `mission_node` 发布红方启动区位姿 `(x=1.20, y=7.00, yaw=-0.4978 rad)`，朝向中间占领区；
4. 等待 AMCL 收到 `amcl_pose`、`bt_navigator` 进入 active；
5. 单点导航到 `(6.20, 5.80)`；
6. 调用 FollowWaypoints 接口依次导航到 `(6.80, 6.60)`、`(5.20, 6.40)`、`(5.00, 5.20)`；
7. 终端会打印 `single goal result: SUCCEEDED`、`waypoints result: SUCCEEDED` 和 `MISSION_COMPLETE`。

无界面验证可使用：

```bash
ros2 launch rm2027_nav task2_nav.launch.py use_gui:=false use_rviz:=false
```

### 两个 launch 文件

本项目只有两个任务级 launch 文件：

- `launch/task1_sim.launch.py`：任务一，负责仿真、机器人、遥控所需的环境、官方地图和 RViz。
- `launch/task2_nav.launch.py`：任务二，包含 `task1_sim.launch.py`，再启动 AMCL、Nav2 navigation stack 和 mission node。

`task2` 不再启动第二个 `map_server`，地图服务仍由 `task1_sim.launch.py` 提供，避免端口/节点冲突。这也保证“任务一和任务二各用一个 launch 文件”的提交要求。

## 关键参数

### 机器人

- 差速驱动，轮距 0.34 m，轮径 0.12 m
- 机器人足迹半径 0.24 m
- 激光雷达：360°，15 Hz，最大 15 m
- 基础坐标系：`base_footprint`
- 驱动插件：`libgazebo_ros_diff_drive.so`
- 激光插件：`libgazebo_ros_ray_sensor.so`

### 地图

- 文件：`maps/RMUL2027_3v3_map/`
- 分辨率：0.025 m/px
- 地图尺寸：512 × 352 px
- origin：`[-0.4, -0.4, 0.0]`
- world 内场：12 m × 8 m
- 仓库中随附官方地图的 pgm/yaml/world/models；`model.config` 的 SDF 版本改为 `1.6` 以匹配 Gazebo Classic 11 的解析器。

### 坐标系

- `map`：地图坐标系
- `odom`：Gazebo 差速轮里程计坐标系
- `base_footprint`：机器人在地面上的投影
- `base_link`：机器人本体
- `laser_link`：激光雷达

TF 关系：`map -> odom -> base_footprint -> base_link -> laser_link`。

## 验证与证据

已在 Ubuntu 22.04.5、ROS 2 Humble、Gazebo 11.10.2 上验证：

- `task1_sim.launch.py` 能在无界面模式下启动，`/map`、`/scan`、`/odom`、`/cmd_vel` 均可用；
- 启动后机器人位于红方启动点 `(1.20, 7.00)`，朝向约 `-28.5°`；
- 用 `/cmd_vel` 发送前进速度后，`odom -> base_footprint` 的位置从 `(1.20, 7.00)` 移动到约 `(1.61, 6.78)`；
- `task2_nav.launch.py` 全程自动设置初始位姿，无需操作 RViz 的 2D Pose Estimate；
- 终端出现 `MISSION_COMPLETE: initial pose + single goal + waypoints`。
- 2026-12-15 连续做了 4 次无界面回归（每次都重新启动仿真和 Nav2），单点导航和路点导航均为 `SUCCEEDED`；另做 1 次默认 GUI 全流程（同时启动 `gzclient` 和 RViz2），同样完成全部任务。

日志摘要保存在 `docs/` 目录中（见 `docs/task1_check.txt`、`docs/task2_mission.txt`、`docs/validation.md`）。

## 常见问题

### 1. 启动后 Gazebo 停在模型数据库

本项目的 `task1_sim.launch.py` 已经将 `GAZEBO_MODEL_DATABASE_URI` 设为空，并显式加入：

```text
<package>/maps/RMUL2027_3v3_map/models
/usr/share/gazebo-11/models
```

如果手动运行 Gazebo 时卡在 `Getting models from[http://models.gazebosim.org/]`，请设置：

```bash
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH=$HOME/rm2027_nav_ws/install/rm2027_nav/share/rm2027_nav/maps/RMUL2027_3v3_map/models:/usr/share/gazebo-11/models
```

### 2. Gazebo 端口被占用

先清理上一次运行的进程，再启动：

```bash
pkill -9 -f gzserver
pkill -9 -f gzclient
pkill -9 -f '/opt/ros/humble'
```

### 3. 任务二启动后一直等待 Nav2

确认已经 source 了工作空间，并且没有同时在另一个终端运行任务一：

```bash
ros2 node list
ros2 action list | grep -E 'navigate_to_pose|follow_waypoints'
ros2 run tf2_ros tf2_echo map base_footprint
```

正常时应看到 `/amcl`、`/bt_navigator`、`/waypoint_follower`、`/controller_server` 和两个 action。 

### 4. 参数文件或地图路径修改后未生效

使用 `colcon build --symlink-install` 重新安装，然后重新 source `install/setup.bash`。修改 `mission_node.py` 后尤其要重新 build，否则运行的是安装目录中的旧副本。

## 仓库结构

```text
rm2027_nav_ws/
├── README.md
├── .gitignore
├── docs/
│   ├── task1_check.txt
│   ├── task2_mission.txt
│   └── validation.md
├── src/
│   └── rm2027_nav/
│       ├── launch/
│       │   ├── task1_sim.launch.py
│       │   └── task2_nav.launch.py
│       ├── config/nav2_params.yaml
│       ├── urdf/rm2027_robot.urdf.xacro
│       ├── scripts/mission_node.py
│       ├── rviz/nav2_view.rviz
│       ├── maps/RMUL2027_3v3_map/
│       ├── CMakeLists.txt
│       └── package.xml
```

## 备注

- 提交前不要把 `build/`、`install/`、`log/`、虚拟机和 ROS 日志提交到仓库。
- 本工程的 `mission_node.py` 会以 AMCL 的 `amcl_pose` 回调确认初始位姿生效，再发送目标。
- RViz 的 2D Pose Estimate 工具仅保留作调试用途；正常启动任务二不需要手动点击。