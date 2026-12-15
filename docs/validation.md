# 导航组本地验证记录

验证日期：2026-12-15  
验证环境：Ubuntu 22.04.5、ROS 2 Humble、Gazebo Classic 11.10.2、Navigation2 1.1.20。

## 任务一

使用命令：

```bash
source /opt/ros/humble/setup.bash
source ~/rm2027_nav_ws/install/setup.bash
ros2 launch rm2027_nav task1_sim.launch.py use_gui:=false use_rviz:=false
```

验证结果：

- 机器人 `rm2027_bot` 成功生成；
- `/map` 成功加载官方 `RMUL2027_3v3_map`，为 512 × 352、0.025 m/cell；
- `/scan`、`/odom`、`/cmd_vel` 均可见；
- 初始位姿在 `odom -> base_footprint` 中为 `(1.200, 7.000)`，朝向约 `-28.5°`；
- 在 `/cmd_vel` 发布约 0.2 m/s 的前进速度后，机器人位置移动到约 `(1.732, 6.711)`。

详细摘要见 [task1_check.txt](task1_check.txt)。

## 任务二

使用命令：

```bash
source /opt/ros/humble/setup.bash
source ~/rm2027_nav_ws/install/setup.bash
ros2 launch rm2027_nav task2_nav.launch.py use_gui:=false use_rviz:=false
```

默认任务流程：

1. 在红方启动点发布初始位姿 `(1.20, 7.00, yaw=-0.4978 rad)`；
2. 调用单点导航到 `(6.20, 5.80)`；
3. 调用路点导航到 `(6.80, 6.60)`、`(5.20, 6.40)`、`(5.00, 5.20)`。

验证结果：

| 运行 | 单点导航 | 路点导航 | 结果 |
| --- | --- | --- | --- |
| 手动全流程验证 | SUCCEEDED | SUCCEEDED | `MISSION_COMPLETE` |
| 默认 GUI 全流程验证 | SUCCEEDED | SUCCEEDED | `MISSION_COMPLETE` |
| 连续回归 1 | SUCCEEDED | SUCCEEDED | `MISSION_COMPLETE` |
| 连续回归 2 | SUCCEEDED | SUCCEEDED | `MISSION_COMPLETE` |
| 连续回归 3 | SUCCEEDED | SUCCEEDED | `MISSION_COMPLETE` |
| 连续回归 4 | SUCCEEDED | SUCCEEDED | `MISSION_COMPLETE` |

每次回归都从干净进程重新启动仿真和 Nav2；终端均出现：

```text
single goal result: SUCCEEDED
waypoints result: SUCCEEDED
MISSION_COMPLETE: initial pose + single goal + waypoints
```

`mission_node.py` 会调用 `BasicNavigator.setInitialPose()`，并等待 `amcl_pose` 回调后再发送导航目标，因此不需要手动点击 RViz 的 2D Pose Estimate。

启动阶段 Nav2 节点打印的 `map`/`odom` 不存在警告是 TF 尚未建立的瞬时信息；mission node 会等待 Nav2 和 AMCL 就绪后才开始任务，不影响最终结果。

日志摘要见 [task2_mission.txt](task2_mission.txt)。

## 关于界面

默认 `use_gui:=true`、`use_rviz:=true` 会同时启动 `gzclient` 和 RViz2。为了做可重复的自动回归，连续回归使用 `use_gui:=false use_rviz:=false` 的无界面模式；无界面模式已经覆盖机器人、地图、传感器、AMCL、Nav2 导航和 mission node 全链路。

另外在虚拟机桌面环境执行了一次不带额外参数的默认启动：

```bash
ros2 launch rm2027_nav task2_nav.launch.py
```

`gzserver`、`gzclient`、RViz2、AMCL、Nav2 和 mission node 均正常启动，最终同样输出 `MISSION_COMPLETE`。由于当前以 SSH 方式自动化运行，VM 的 Wayland 桌面截图权限受限，因此没有把桌面录屏作为自动回归项。

## 干净克隆验证

为验证 README 的克隆和编译步骤，将本地 Git 仓库重新克隆到 `/tmp/rm2027_clean_ws`，执行：

```bash
git clone ~/rm2027_nav_ws /tmp/rm2027_clean_ws
cd /tmp/rm2027_clean_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

编译成功，随后从干净克隆中启动任务一（无界面模式），机器人成功生成，官方地图成功加载，`/map`、`/scan`、`/odom`、`/cmd_vel` 均正常出现。
