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

    default_slam_params = PathJoinSubstitution(
        [this_pkg, "config", "slam_params.yaml"]
    )

    nav2_navigation_launch = PathJoinSubstitution(
        [FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"]
    )
    slam_toolbox_launch = PathJoinSubstitution(
        [FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"]
    )

    declare_slam_params_file = DeclareLaunchArgument(
        name="slam_params_file",
        default_value=default_slam_params,
        description="Full path to SLAM Toolbox params file",
    )
    declare_use_sim_time = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="true",
        description="Use simulation clock",
    )
    declare_rviz = DeclareLaunchArgument(
        name="rviz",
        default_value="false",
        description="Launch RViz2",
    )

    # Nav2 without map server / AMCL (local planning + costmaps only)
    nav2_navigation_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_navigation_launch),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )

    # SLAM Toolbox online async mapping
    slam_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(slam_toolbox_launch),
        launch_arguments={
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "slam_params_file": LaunchConfiguration("slam_params_file"),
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
        declare_slam_params_file,
        declare_use_sim_time,
        declare_rviz,
        nav2_navigation_ld,
        slam_ld,
        rviz2,
    ])
