"""Launch Go2 in Gazebo with sensors, CHAMP gait controller, and Nav2 bridges.

Usage:
    # AWS Small House (default)
    ros2 launch vector_go2_gazebo gazebo.launch.py

    # Custom world
    ros2 launch vector_go2_gazebo gazebo.launch.py world:=indoor_house

    # Headless (no GUI)
    ros2 launch vector_go2_gazebo gazebo.launch.py gui:=false
"""
import os

import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


# ---------------------------------------------------------------------------
# World presets: name → (package, world_file, spawn_x, spawn_y, spawn_z, yaw)
# ---------------------------------------------------------------------------
_WORLD_PRESETS = {
    "aws_house": (
        "aws_robomaker_small_house_world",
        "worlds/small_house.world",
        "0.0", "0.0", "0.35", "0.0",
    ),
    "indoor_house": (
        "vector_go2_gazebo",
        "worlds/indoor_house.world",
        "10.0", "6.5", "0.35", "0.0",
    ),
    "empty": (
        "vector_go2_gazebo",
        "worlds/empty_flat.world",
        "0.0", "0.0", "0.35", "0.0",
    ),
}

_DEFAULT_WORLD = "aws_house"


def _resolve_world(world_arg: str) -> tuple[str, str, str, str, str, str]:
    """Resolve a world preset name or absolute path to (world_path, x, y, z, yaw)."""
    if world_arg in _WORLD_PRESETS:
        pkg, wfile, x, y, z, yaw = _WORLD_PRESETS[world_arg]
        world_path = os.path.join(get_package_share_directory(pkg), wfile)
        return world_path, x, y, z, yaw
    # Treat as absolute path
    return world_arg, "0.0", "0.0", "0.35", "0.0"


def generate_launch_description():

    # Package share directories
    go2_descr_share = get_package_share_directory("go2_description")
    go2_config_share = get_package_share_directory("go2_config")
    vg2_gazebo_share = get_package_share_directory("vector_go2_gazebo")
    champ_gazebo_share = get_package_share_directory("champ_gazebo")

    # Config file paths
    joints_config = os.path.join(go2_config_share, "config/joints/joints.yaml")
    gait_config = os.path.join(go2_config_share, "config/gait/gait.yaml")
    links_config = os.path.join(go2_config_share, "config/links/links.yaml")
    gazebo_config = os.path.join(champ_gazebo_share, "config/gazebo.yaml")
    default_rviz_config = os.path.join(vg2_gazebo_share, "config/default.rviz")

    # Locomotion mode: "planar" (default, stable) or "champ" (legged, unstable)
    locomotion = os.environ.get("GO2_LOCOMOTION", "planar")
    if locomotion == "planar":
        robot_model_path = os.path.join(go2_descr_share, "xacro/go2_planar.xacro")
    else:
        robot_model_path = os.path.join(go2_descr_share, "xacro/go2_sensor.xacro")

    # Resolve world preset
    world_name = os.environ.get("GO2_WORLD", _DEFAULT_WORLD)
    world_path, spawn_x, spawn_y, spawn_z, spawn_yaw = _resolve_world(world_name)
    # planar mode: spawn at standing height (ground_contact_plate at z-0.30 from base)
    if locomotion == "planar":
        spawn_z = "0.32"

    # Build GAZEBO_MODEL_PATH — include all known model directories
    gazebo_model_paths = [
        os.environ.get("GAZEBO_MODEL_PATH", ""),
    ]
    # Add AWS house models if the package is installed
    try:
        aws_share = get_package_share_directory("aws_robomaker_small_house_world")
        aws_share_models = os.path.join(aws_share, "models")
        if os.path.isdir(aws_share_models):
            gazebo_model_paths.append(aws_share_models)
    except Exception:
        pass
    # Add our own gazebo models
    our_models = os.path.join(vg2_gazebo_share, "models")
    if os.path.isdir(our_models):
        gazebo_model_paths.append(our_models)

    gazebo_model_path_str = ":".join(p for p in gazebo_model_paths if p)

    # -----------------------------------------------------------------------
    # Launch arguments
    # -----------------------------------------------------------------------
    declare_world = DeclareLaunchArgument(
        "world", default_value=world_path,
        description="World preset name (aws_house, indoor_house, empty) or absolute .world path",
    )
    declare_gui = DeclareLaunchArgument(
        "gui", default_value="true",
        description="Launch Gazebo client GUI",
    )
    declare_rviz = DeclareLaunchArgument(
        "rviz", default_value="true",
        description="Launch RViz2",
    )
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
    )
    declare_robot_name = DeclareLaunchArgument(
        "robot_name", default_value="go2",
    )
    declare_init_x = DeclareLaunchArgument("world_init_x", default_value=spawn_x)
    declare_init_y = DeclareLaunchArgument("world_init_y", default_value=spawn_y)
    declare_init_z = DeclareLaunchArgument("world_init_z", default_value=spawn_z)
    declare_init_yaw = DeclareLaunchArgument("world_init_heading", default_value=spawn_yaw)

    # -----------------------------------------------------------------------
    # Environment
    # -----------------------------------------------------------------------
    set_gazebo_model_path = SetEnvironmentVariable(
        "GAZEBO_MODEL_PATH", gazebo_model_path_str,
    )
    set_gazebo_gui_ini = SetEnvironmentVariable(
        "GAZEBO_GUI_INI_FILE",
        os.path.join(vg2_gazebo_share, "config/gui.ini"),
    )

    # -----------------------------------------------------------------------
    # Gazebo
    # -----------------------------------------------------------------------
    start_gazebo_server = ExecuteProcess(
        cmd=[
            "gzserver",
            "-s", "libgazebo_ros_init.so",
            "-s", "libgazebo_ros_factory.so",
            LaunchConfiguration("world"),
            "--ros-args",
            "--params-file", gazebo_config,
        ],
        output="screen",
    )

    start_gazebo_client = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration("gui")),
        cmd=["gzclient"],
        output="screen",
    )

    # -----------------------------------------------------------------------
    # CHAMP bringup (only for champ locomotion mode)
    # -----------------------------------------------------------------------
    champ_actions = []
    if locomotion == "champ":
        champ_bringup_ld = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("champ_bringup"),
                    "launch", "bringup.launch.py",
                )
            ),
            launch_arguments={
                "description_path": robot_model_path,
                "joints_map_path": joints_config,
                "links_map_path": links_config,
                "gait_config_path": gait_config,
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "robot_name": LaunchConfiguration("robot_name"),
                "gazebo": "true",
                "lite": "false",
                "rviz": "false",
                "joint_controller_topic": "joint_group_effort_controller/joint_trajectory",
                "hardware_connected": "false",
                "publish_foot_contacts": "false",
                "close_loop_odom": "true",
            }.items(),
        )
        champ_actions = [champ_bringup_ld]
    else:
        # Planar mode: just robot_state_publisher (no CHAMP controller)
        import xacro
        robot_description = xacro.process_file(robot_model_path).toxml()
        robot_state_pub = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": True,
                "publish_frequency": 50.0,
            }],
            output="screen",
        )
        champ_actions = [robot_state_pub]

    # -----------------------------------------------------------------------
    # Spawn robot
    # -----------------------------------------------------------------------
    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        output="screen",
        arguments=[
            "-entity", LaunchConfiguration("robot_name"),
            "-topic", "/robot_description",
            "-x", LaunchConfiguration("world_init_x"),
            "-y", LaunchConfiguration("world_init_y"),
            "-z", LaunchConfiguration("world_init_z"),
            "-R", "0", "-P", "0",
            "-Y", LaunchConfiguration("world_init_heading"),
        ],
    )

    # -----------------------------------------------------------------------
    # ros2_control controllers (only for champ mode)
    # -----------------------------------------------------------------------
    controller_actions = []
    if locomotion == "champ":
        load_joint_states_controller = ExecuteProcess(
            cmd=["ros2", "control", "load_controller",
                 "--set-state", "active", "joint_states_controller"],
            output="screen",
        )
        load_effort_controller = ExecuteProcess(
            cmd=["ros2", "control", "load_controller",
                 "--set-state", "active", "joint_group_effort_controller"],
            output="screen",
        )
        contact_sensor = Node(
            package="champ_gazebo",
            executable="contact_sensor",
            output="screen",
            parameters=[
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
                links_config,
            ],
        )
        controller_actions = [load_joint_states_controller, load_effort_controller, contact_sensor]

    pointcloud_to_laserscan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        remappings=[
            ("cloud_in", "/mid360/pointcloud"),
            ("scan", "/scan"),
        ],
        parameters=[{
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "target_frame": "base_link",
            "transform_tolerance": 0.01,
            "min_height": 0.05,
            "max_height": 0.5,
            "angle_min": -3.14159,
            "angle_max": 3.14159,
            "angle_increment": 0.0087,
            "scan_time": 0.1,
            "range_min": 0.1,
            "range_max": 12.0,
            "use_inf": True,
        }],
    )

    # -----------------------------------------------------------------------
    # RViz2
    # -----------------------------------------------------------------------
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", default_rviz_config],
        condition=IfCondition(LaunchConfiguration("rviz")),
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    # -----------------------------------------------------------------------
    actions = [
        # Environment
        set_gazebo_model_path,
        set_gazebo_gui_ini,
        # Arguments
        declare_world,
        declare_gui,
        declare_rviz,
        declare_use_sim_time,
        declare_robot_name,
        declare_init_x,
        declare_init_y,
        declare_init_z,
        declare_init_yaw,
        # Gazebo
        start_gazebo_server,
        start_gazebo_client,
        # Robot (mode-dependent)
        *champ_actions,
        spawn_robot,
        *controller_actions,
        # Sensors
        pointcloud_to_laserscan,
        # Viz
        rviz2,
    ]
    return LaunchDescription(actions)
