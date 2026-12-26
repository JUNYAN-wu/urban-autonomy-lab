"""Launch the city simulation and optional navigator."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("city_drive_lab"))
    gazebo = Path(get_package_share_directory("gazebo_ros"))
    plugin_path = os.pathsep.join(filter(None, [
        str(Path(get_package_prefix("city_drive_lab")) / "lib"), os.environ.get("GAZEBO_PLUGIN_PATH")]))
    args = [DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("navigate", default_value="true"),
            DeclareLaunchArgument("visualize", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("lookahead", default_value="3.0"),
            DeclareLaunchArgument("output_dir", default_value="~/city_drive_results"),
            DeclareLaunchArgument("auto_goal", default_value="true"),
            DeclareLaunchArgument("goal_x", default_value="-30.0"),
            DeclareLaunchArgument("goal_y", default_value="8.25"),
            DeclareLaunchArgument("speed", default_value="5.0")]
    return LaunchDescription(args + [
        SetEnvironmentVariable("GAZEBO_PLUGIN_PATH", plugin_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / "launch/gzserver.launch.py")),
            launch_arguments={"world": str(share / "worlds/city_block_3x3.world")}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / "launch/gzclient.launch.py")),
            condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="gazebo_ros", executable="spawn_entity.py",
             arguments=["-entity","urban_car","-file",str(share / "models/car.sdf"),
                        "-x","-144.827812","-y","-6.393149","-Y","0.677608751",
                        "-z","0.02","-timeout","60"],
             output="screen"),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["0","0","0","0","0","0","map","odom"]),
        Node(package="city_drive_lab", executable="city_navigator",
             condition=IfCondition(LaunchConfiguration("navigate")), output="screen",
             parameters=[{"use_sim_time": True,
                 "auto_goal": ParameterValue(LaunchConfiguration("auto_goal"), value_type=bool),
                 "goal_x": ParameterValue(LaunchConfiguration("goal_x"), value_type=float),
                 "goal_y": ParameterValue(LaunchConfiguration("goal_y"), value_type=float),
                 "speed": ParameterValue(LaunchConfiguration("speed"), value_type=float),
                 "lookahead": ParameterValue(LaunchConfiguration("lookahead"), value_type=float),
                 "output_dir": ParameterValue(LaunchConfiguration("output_dir"), value_type=str)}]),
        Node(package="city_drive_lab", executable="city_visualizer",
             condition=IfCondition(LaunchConfiguration("visualize")),
             parameters=[{"use_sim_time": True}], output="screen"),
        Node(package="rviz2", executable="rviz2",
             condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", str(share / "rviz/city.rviz")],
             parameters=[{"use_sim_time": True}], output="screen"),
    ])
