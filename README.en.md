# Urban Autonomy Lab

ROS 2 Humble and Gazebo Classic 11 navigation on a curved boulevard with a junction and two designated U-turn openings.

See [中文说明](README.md) for installation, traffic rules, references and limitations.

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch city_drive_lab city.launch.py gui:=true rviz:=true
```

The default mission changes lanes around a parked car, makes a U-turn at a designated opening and proceeds west. Both ego and parked cars have a 4.2 × 1.8 × 1.5 m collision envelope. The planner follows directed lane connections and checks vehicle footprints against static obstacles. The controller limits speed for curves and stops at junction approaches and U-turn openings.

Use `auto_goal:=false` to select goals in RViz. Run `ros2 run city_drive_lab city_benchmark` for straight, turn and U-turn scenarios. Reports are saved under `~/city_drive_benchmarks/`.

Other vehicles and pedestrians are stationary. Dynamic perception and right-of-way negotiation are outside the scope of this simulation.
