#!/usr/bin/env python3
"""Task 1: start the RMUL2027 world, the robot, the official map and RViz."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.actions import TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("rm2027_nav")
    gazebo_ros_share = get_package_share_directory("gazebo_ros")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_gui = LaunchConfiguration("use_gui")
    use_rviz = LaunchConfiguration("use_rviz")

    robot_xacro = os.path.join(pkg_share, "urdf", "rm2027_robot.urdf.xacro")
    robot_description = ParameterValue(
        Command(["xacro ", robot_xacro]),
        value_type=str,
    )

    map_root = os.path.join(pkg_share, "maps", "RMUL2027_3v3_map")
    world_file = os.path.join(map_root, "RMUL2027_3v3_map.world")
    map_yaml = os.path.join(map_root, "RMUL2027_3v3_map.yaml")
    models_dir = os.path.join(map_root, "models")
    rviz_config = os.path.join(pkg_share, "rviz", "nav2_view.rviz")

    # The stock sun/ground_plane models are needed by the world; the arena model
    # comes from this repo. The default model database is disabled because this
    # exam machine may be offline and the first-boot model fetch can hang Gazebo.
    model_dirs = [models_dir, "/usr/share/gazebo-11/models"]
    if os.environ.get("GAZEBO_MODEL_PATH"):
        model_dirs.append(os.environ["GAZEBO_MODEL_PATH"])
    gz_model_path = ":".join(model_dirs)

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, "launch", "gzserver.launch.py")
        ),
        launch_arguments={
            "world": world_file,
            "verbose": "false",
        }.items(),
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, "launch", "gzclient.launch.py")
        ),
        condition=IfCondition(use_gui),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": use_sim_time,
            }
        ],
    )

    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_rm2027_robot",
        output="screen",
        arguments=[
            "-topic", "robot_description",
            "-entity", "rm2027_bot",
            "-x", "1.20",
            "-y", "7.00",
            "-z", "0.05",
            "-Y", "-0.4978",
            "-timeout", "120",
        ],
    )

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            {
                "yaml_filename": map_yaml,
                "use_sim_time": use_sim_time,
            }
        ],
    )
    map_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        output="screen",
        parameters=[
            {
                "autostart": True,
                "node_names": ["map_server"],
                "use_sim_time": use_sim_time,
            }
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(use_rviz),
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo /clock",
            ),
            DeclareLaunchArgument(
                "use_gui",
                default_value="true",
                description="Start the Gazebo client window",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz2",
            ),
            SetEnvironmentVariable("GAZEBO_MODEL_PATH", gz_model_path),
            SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
            gzserver,
            gzclient,
            robot_state_publisher,
            joint_state_publisher,
            TimerAction(period=2.0, actions=[spawn_robot]),
            TimerAction(period=3.0, actions=[map_server]),
            TimerAction(period=4.0, actions=[map_lifecycle_manager]),
            TimerAction(period=4.0, actions=[rviz]),
        ]
    )
