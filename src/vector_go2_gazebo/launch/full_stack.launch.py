import os

import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    vg2_gazebo_share = launch_ros.substitutions.FindPackageShare(
        package="vector_go2_gazebo"
    ).find("vector_go2_gazebo")
    vg2_nav_share = launch_ros.substitutions.FindPackageShare(
        package="vector_go2_navigation"
    ).find("vector_go2_navigation")

    default_world_path = os.path.join(vg2_gazebo_share, "worlds/indoor_house.world")
    default_map_path = os.path.join(vg2_nav_share, "maps/map.yaml")
    default_nav_params = os.path.join(vg2_nav_share, "config/nav2_params.yaml")
    default_slam_params = os.path.join(vg2_nav_share, "config/slam_params.yaml")

    # Launch argument declarations
    declare_mode = DeclareLaunchArgument(
        "mode",
        default_value="nav",
        description="Operation mode: 'slam' for mapping, 'nav' for navigation with pre-built map",
    )
    declare_world = DeclareLaunchArgument(
        "world",
        default_value=default_world_path,
        description="Path to Gazebo world file",
    )
    declare_map_file = DeclareLaunchArgument(
        "map_file",
        default_value=default_map_path,
        description="Path to pre-built map yaml (used in nav mode)",
    )
    declare_rviz = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Launch RViz2",
    )
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation clock",
    )
    declare_gui = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Launch Gazebo GUI",
    )

    # Gazebo + CHAMP + sensors
    gazebo_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(vg2_gazebo_share, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "rviz": "false",  # RViz handled by nav launches
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "gui": LaunchConfiguration("gui"),
        }.items(),
    )

    # SLAM mode
    slam_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("vector_go2_navigation"),
                "launch",
                "slam.launch.py",
            )
        ),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration("mode"), "' == 'slam'"])
        ),
    )

    # Navigation mode
    nav_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("vector_go2_navigation"),
                "launch",
                "navigation.launch.py",
            )
        ),
        launch_arguments={
            "map": LaunchConfiguration("map_file"),
            "params_file": default_nav_params,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
        condition=IfCondition(
            PythonExpression(["'", LaunchConfiguration("mode"), "' == 'nav'"])
        ),
    )

    return LaunchDescription([
        declare_mode,
        declare_world,
        declare_map_file,
        declare_rviz,
        declare_use_sim_time,
        declare_gui,
        gazebo_ld,
        slam_ld,
        nav_ld,
    ])
