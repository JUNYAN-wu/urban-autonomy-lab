# 城市自主导航实验室

基于 ROS 2 Humble、Gazebo Classic 11 的城市道路导航实验。场景包含弯曲主路、交叉口、中央分隔带和两个允许掉头的开口。规划器使用有向车道图，控制器使用阿克曼运动学与 Pure Pursuit。

## 运行

在 Ubuntu 22.04 安装 ROS 2 Humble 后，在仓库根目录执行

```bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-dev \
  ros-humble-tf2-ros ros-humble-ament-cmake-pytest ros-humble-rviz2 \
  python3-colcon-common-extensions python3-pytest
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch city_drive_lab city.launch.py gui:=true rviz:=true
```

默认任务从主路西端出发，变道绕过停放车辆，在东侧开口掉头，驶向西行车道目标。关闭 Gazebo 图形窗口可设置 `gui:=false`。退出时按 Ctrl+C，同一 ROS 域内仅启动一个仿真实例。

在 RViz 使用 **2D Goal Pose** 点击目标车道。当前仅使用目标位置，忽略目标朝向。橙色为规划路径，青色为实际轨迹。手动任务可用 `auto_goal:=false` 启动。也可在另一个已 source 工作区的终端发送目标

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: -30.0, y: 8.25}, orientation: {w: 1.0}}}"
```

## 场景与规则

本实验参考以下公开资料，采用简化的仿真规则

- [《道路交通安全法实施条例》第 49 条](https://jtgl.beijing.gov.cn/jgj/jgxx/flfg/xzfg/119781/index.html)规定掉头禁行地点及不得妨碍其他车辆和行人正常通行的要求。
- [郑州市政府关于城市车道宽度的说明](https://public.zhengzhou.gov.cn/D1102X/6668714.jhtml)介绍了不同车道宽度及交叉口设计参考。本场景采用 3.5 m 车道。

主路双向各两车道，中央有分隔带。白色虚线段允许变道，路口附近及掉头开口附近限制变道。车辆靠右行驶，左转从左车道进入，右转从右车道进入。只在指定开口从左车道掉头，掉头前停车确认，避开静态障碍。交叉口采用全停规则，车头在停止线前停留至少 1 秒。行人附近 10 m 内限速 1.5 m/s。

自车和停放车辆的碰撞包络均为 4.2 × 1.8 × 1.5 m，轴距为 2.65 m。行人为独立的小尺寸模型。道路和模型可由 `python3 tools/generate_city_world.py` 重新生成。

## 规划与控制

路网由曲线中心线生成，车道跟随中心线法向偏移。Dijkstra 搜索只使用合法的直行、转弯、变道和掉头连接，并对变道和掉头增加代价。规划时用车辆朝向包围框与障碍物包围框检查间距。控制器根据路径曲率和前方制动距离限制速度，使用后轴作为车辆参考点。仿真任务的轨迹和指标写入 `~/city_drive_results/`。

本项目的障碍车辆和行人均为静态模型。停车等待采用固定时长，尚无移动交通参与者的感知、预测、路权协商或实时让行。实际道路设计和驾驶需遵守当地完整法规，本实验不用于实车安全认证。

## 测试

```bash
colcon test --packages-select city_drive_lab
colcon test-result --verbose
ros2 run city_drive_lab city_benchmark
ros2 run city_drive_lab city_benchmark --only uturn
```

评估器在独立 ROS 域和 Gazebo 端口依次运行直行、转弯、掉头场景，报告保存在 `~/city_drive_benchmarks/`。可通过 `--domain`、`--gazebo-port` 避免端口冲突。仓库 `examples/` 中的图表属于早期街区版本。
