# 城市自主导航实验室

基于 ROS 2 Humble 和 Gazebo Classic 11 的阿克曼运动学导航实验。项目将街区路网、静态障碍约束、全局规划、路径跟踪和任务评估串联起来。

![默认任务轨迹](examples/default_mission.svg)

## 快速开始

推荐 Ubuntu 22.04，已安装 ROS 2 Humble。虚拟机可使用无图形模式。

```bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-dev \
  ros-humble-tf2-ros ros-humble-ament-cmake-pytest ros-humble-rviz2 \
  python3-colcon-common-extensions python3-pytest
source /opt/ros/humble/setup.bash
# 在仓库根目录构建
colcon build --symlink-install
source install/setup.bash
ros2 launch city_drive_lab city.launch.py
```

默认从街区西南侧出发，规划至地图坐标 `(-28.25, 12.0)`。无图形运行可添加 `gui:=false`。每次只启动一个 Gazebo 实例。Ctrl+C 结束。

## 设置目标

关闭自动目标后启动：

```bash
ros2 launch city_drive_lab city.launch.py auto_goal:=false
```

在另一个已 source 工作区的终端发送地图坐标。目标应靠近可通行车道，目标姿态目前不参与规划。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: -28.25, y: 12.0}, orientation: {w: 1.0}}}"
```

运行中可再次发送目标。规划失败时停车并在 `/mission_status` 报告原因。也可使用 `navigate:=false` 关闭导航节点，向 `/cmd_vel` 发送速度指令。线速度单位为 m/s，角速度单位为 rad/s。

## 系统结构

```mermaid
flowchart LR
    G[地图目标] --> N[导航节点]
    W[街区世界与静态障碍] --> R[有向车道路网]
    R --> D[Dijkstra 路由]
    N --> D
    D --> P[参考路径]
    P --> C[Pure Pursuit]
    O[里程计] --> C
    C --> V[cmd_vel]
    V --> S[阿克曼运动学插件]
    S --> O
    C --> E[误差与任务记录]
```

路网在每个路口设置有向入口和出口，转弯使用三次曲线连接。规划器剔除与静态障碍扩张框相交的边，并在剩余路网上搜索。跟踪器根据前视点计算曲率，限制转向角并在弯道减速。

插件以车辆后轴为运动学参考点，将 `angular.z` 的偏航角速度转换为转向角，限制转向速率和加速度。仿真位姿直接生成理想里程计，`map` 与 `odom` 在本实验中重合。

## 实验结果

在 Ubuntu 22.04、Humble、Gazebo 11 的无图形仿真中，默认任务完成约 54.2 m 的规划路线，耗时 28.5 仿真秒。路径误差 RMSE 约 0.024 m，最大误差约 0.075 m。另一次运行中途发送的新目标也完成了跟踪。

[指标](examples/default_mission.json) · [实际轨迹](examples/default_mission.csv) · [参考路径](examples/default_mission.route.csv)

参考路径与实际轨迹均由最终验收运行导出。每次任务完成或超时后，节点将轨迹、参考路径和 JSON 指标写入 `~/city_drive_results/`。

```bash
python3 tools/plot_mission.py examples/default_mission.csv \
  examples/default_mission.route.csv --output mission.svg
```

## RViz 可视化

```bash
ros2 launch city_drive_lab city.launch.py gui:=false rviz:=true
```

RViz 显示城市道路、建筑、静态障碍、车辆、规划路径和实际轨迹。橙色为规划路径，青色为里程计轨迹。使用工具栏的 **2D Nav Goal** 在车道附近点击并拖动可发送新目标。当前规划只使用目标位置。

如需同时打开 Gazebo，将 `gui` 设为 `true`。只运行后台仿真时可设置 `visualize:=false` 关闭可视化节点。

## 自动化评估

先构建并 source 工作区，在 Ubuntu 终端运行：

```bash
ros2 run city_drive_lab city_benchmark
ros2 run city_drive_lab city_benchmark --repeat 2 --speed 1.5 --lookahead 2.5
```

评估器依次启动无图形仿真，默认包含直行、转弯和静态受阻绕行场景。每次运行生成轨迹、参考路径、指标和启动日志。汇总输出包含 `report.md`、`report.json`、`runs.csv`、`rmse.svg` 和 `config.json`，默认保存在 `~/city_drive_benchmarks/时间戳/`。

```bash
# 单独运行一个场景，输出目录必须尚不存在
ros2 run city_drive_lab city_benchmark --only turn --output ~/turn_benchmark
# 查看所有参数
ros2 run city_drive_lab city_benchmark --help
```

成功率按全部运行次数计算，耗时和 RMSE 均值仅统计成功任务。规划失败、启动退出和墙钟超时会记录为失败。已验证的[三场景报告](examples/benchmark/report.md)每个场景运行一次，速度为 2.0 m/s，前视距离为 2.5 m。单次结果供复现参考，比较参数时建议增加重复次数。

评估器默认使用 ROS 域 82 和 Gazebo 端口 11382，必要时通过 `--domain` 和 `--gazebo-port` 修改以避免与其他实例冲突。

## 测试

```bash
colcon test --packages-select city_drive_lab
colcon test-result --verbose
```

单元测试覆盖路网规划、静态障碍过滤、绕行、不可达目标、转向限幅和评估汇总。GitHub Actions 运行纯 Python 路网测试。Gazebo 端到端测试需要 ROS 仿真环境。

## 目录与来源

- `src/city_drive_lab/city_drive_lab/routing.py` 路网、投影与控制几何。
- `src/city_drive_lab/city_drive_lab/navigator.py` ROS 目标处理、跟踪与记录。
- `src/city_drive_lab/src/bicycle_plugin.cpp` Gazebo 运动学插件。
- `src/city_drive_lab/city_drive_lab/visualization.py` RViz 话题发布。
- `src/city_drive_lab/city_drive_lab/benchmark.py` 批量评估与报告。
- `src/city_drive_lab/config/scenarios.json` 默认评估场景。
- `src/city_drive_lab/worlds/` 街区场景。
- `src/city_drive_lab/models/` 简化车辆模型。

街区世界来自旧工作区 `urban_nav/worlds/city_block_3x3.world`，移除了旧版目标标记、GUI 和状态插件。路网设计参考旧版 `nav_grid_map.py`。导航与车辆接口已重新实现。

## 范围与限制

本项目使用运动学仿真，车轮为视觉模型，未模拟轮胎动力学。障碍约束使用场景中的静态包围框，尚无动态障碍感知、在线避障、SLAM 或定位噪声。指标来自理想仿真里程计，不能代表实车定位精度。路网过滤会剔除整条受阻边，部分目标可能无法规划。该项目适合导航流程与控制算法实验。
