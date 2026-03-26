import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    this_pkg = FindPackageShare("vector_go2_navigation")

    default_params_file = PathJoinSubstitution(
        [this_pkg, "config", "nav2_params.yaml"]
    )
    default_map_file = PathJoinSubstitution(
        [this_pkg, "maps", "map.yaml"]
    )

    nav2_bringup_launch = PathJoinSubstitution(
        [FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"]
    )

    declare_map = DeclareLaunchArgument(
        name="map",
        default_value=default_map_file,
        description="Full path to map yaml file",
    )
    declare_params_file = DeclareLaunchArgument(
        name="params_file",
        default_value=default_params_file,
        description="Full path to Nav2 params file",
    )
    declare_use_sim_time = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="true",
        description="Use simulation clock",
    )
    declare_rviz = DeclareLaunchArgument(
        name="rviz",
        default_value="false",
        description="Launch RViz2 with navigation display",
    )

    nav2_bringup_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_bringup_launch),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d",
            PathJoinSubstitution(
                [FindPackageShare("vector_go2_gazebo"), "config", "default.rviz"]
            ),
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    return LaunchDescription([
        declare_map,
        declare_params_file,
        declare_use_sim_time,
        declare_rviz,
        nav2_bringup_ld,
        rviz2,
    ])
