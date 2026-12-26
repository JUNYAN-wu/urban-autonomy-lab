# Urban Autonomy Lab

A ROS 2 Humble and Gazebo Classic 11 urban navigation lab. It combines a directed road graph, static obstacle filtering, Dijkstra routing, Pure Pursuit tracking and mission evaluation with a kinematic bicycle model.

[中文说明](README.md)

Build from the repository root after installing the dependencies listed in the Chinese README.

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch city_drive_lab city.launch.py gui:=false
```

The default mission completed in 28.5 simulated seconds with an odometry-based path RMSE of approximately 0.024 m. [Trajectory](examples/default_mission.svg) and [metrics](examples/default_mission.json) are included.

Set `auto_goal:=false` to send `geometry_msgs/msg/PoseStamped` goals to `/goal_pose` in the map frame. Goal orientation is currently ignored. Results are saved under `~/city_drive_results/`.

The model uses ideal kinematic motion and static obstacle boxes. Dynamic obstacle perception, tire dynamics and SLAM are outside the current scope. The street world was adapted from the previous `urban_nav` workspace.

## RViz and benchmarks

Launch RViz with the headless simulator using `ros2 launch city_drive_lab city.launch.py gui:=false rviz:=true`. The 2D Nav Goal tool sends goals in the map frame.

Run `ros2 run city_drive_lab city_benchmark` for the three headless scenarios. Use `--repeat`, `--speed`, `--lookahead` or `--only` to customize runs. Reports are written under `~/city_drive_benchmarks/`. Means include successful runs only.
