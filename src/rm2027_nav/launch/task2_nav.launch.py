#!/usr/bin/env python3
"""Task 2: include task 1, add localization/Nav2 and run the programmatic mission."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rm2027_nav")
    nav2_bringup_share = get_package_share_directory("nav2_bringup")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_gui = LaunchConfiguration("use_gui")
    use_rviz = LaunchConfiguration("use_rviz")
    params_file = LaunchConfiguration("params_file")

    task1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "task1_sim.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "use_gui": use_gui,
            "use_rviz": use_rviz,
        }.items(),
    )

    navigation_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": "true",
            "use_composition": "False",
        }.items(),
    )

    # The map is already served and activated by task1_sim.launch.py, so only
    # AMCL is added here. This avoids starting two map_servers.
    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[
            params_file,
            {"use_sim_time": use_sim_time},
        ],
    )
    amcl_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_amcl",
        output="screen",
        parameters=[
            {
                "autostart": True,
                "node_names": ["amcl"],
                "use_sim_time": use_sim_time,
            }
        ],
    )

    mission = Node(
        package="rm2027_nav",
        executable="mission_node.py",
        name="mission_node",
        output="screen",
        emulate_tty=True,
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
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(pkg_share, "config", "nav2_params.yaml"),
                description="Full path to the Nav2 parameter file",
            ),
            task1,
            navigation_stack,
            TimerAction(period=4.0, actions=[amcl]),
            TimerAction(period=5.0, actions=[amcl_lifecycle_manager]),
            TimerAction(period=6.0, actions=[mission]),
        ]
    )
