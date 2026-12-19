"""Start the MAPF warehouse and spawn the robots from its map configuration."""

import shlex
import sys
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from clearpath_config.clearpath_config import ClearpathConfig
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution

PROJECT = Path(__file__).resolve().parents[1]
WORLD = PROJECT / "worlds" / "mapf_warehouse.sdf"
# ROS can load this file from outside the checkout.
sys.path.insert(0, str(PROJECT))


def wait_for_topic(topic, message_type, timeout, name):
    return ExecuteProcess(
        cmd=[
            "timeout", timeout, "ros2", "topic", "echo", topic, message_type,
            "--once", "--no-daemon",
        ],
        name=name,
        output="log",
    )


def continue_when_ready(process, actions, failure_reason):
    def on_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [Shutdown(reason=failure_reason)]
        return actions

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))


def launch_warehouse(context):
    from planner.common import Grid, load_config, spawn_pose

    setup_root = Path(LaunchConfiguration("setup_root").perform(context)).expanduser().resolve()
    generate = LaunchConfiguration("generate").perform(context)
    headless = LaunchConfiguration("headless").perform(context)
    config = load_config()
    robots = config["robots"]
    grid = Grid(**config["grid"])
    world_name = ElementTree.parse(WORLD).getroot().find("world").attrib["name"]
    clearpath_launch = Path(get_package_share_directory("clearpath_gz")) / "launch"

    if not robots:
        raise ValueError("config/map_config.json must define at least one robot.")

    startup = []
    for index, robot in enumerate(robots, start=1):
        setup = setup_root / f"robot{index}"
        robot_yaml = setup / "robot.yaml"
        if not robot_yaml.is_file():
            raise FileNotFoundError(f"Missing Clearpath configuration: {robot_yaml}. See README.md.")

        namespace = robot["namespace"].strip("/")
        actual_namespace = ClearpathConfig(str(robot_yaml)).system.namespace
        if actual_namespace != namespace:
            raise ValueError(f"{robot_yaml} uses {actual_namespace!r}, expected {namespace!r}.")

        x, y, yaw = spawn_pose(grid, robot)
        # Independent launch contexts keep Clearpath's deferred generation callbacks
        # and their launch arguments scoped to each robot.
        spawn = ExecuteProcess(
            cmd=[
                "ros2", "launch", "clearpath_gz", "robot_spawn.launch.py",
                f"setup_path:={setup}", f"world:={world_name}", f"generate:={generate}",
                f"x:={x}", f"y:={y}", f"yaw:={yaw}",
            ],
            name=f"spawn_{namespace}",
            output="screen",
        )
        # A model can be visible before ros2_control is active. Wait for raw
        # drive odometry so the next spawn cannot interrupt controller activation.
        odom = f"/{namespace}/platform/odom"
        ready = wait_for_topic(odom, "nav_msgs/msg/Odometry", "90s", f"wait_for_{namespace}")
        startup.append((spawn, ready, odom))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(clearpath_launch / "gz_sim.launch.py")),
        launch_arguments={
            # Clearpath appends .sdf and passes the path through a shell.
            "world": shlex.quote(str(WORLD.with_suffix(""))),
            "setup_path": str(setup_root / "robot1"),
            "headless": headless,
            "on_exit_shutdown": "true",
        }.items(),
    )
    wait_for_clock = wait_for_topic("/clock", "rosgraph_msgs/msg/Clock", "60s", "wait_for_gazebo")

    handlers = []
    for index, (_, ready, odom) in enumerate(startup):
        next_actions = (
            list(startup[index + 1][:2]) if index + 1 < len(startup)
            else [LogInfo(msg="All Husky drive controllers are ready.")]
        )
        handlers.append(continue_when_ready(
            ready, next_actions, f"No drive odometry on {odom}. Check the Clearpath spawner log."
        ))

    return [
        *handlers,
        continue_when_ready(
            wait_for_clock, list(startup[0][:2]),
            "Gazebo /clock did not become available. Check the Gazebo log.",
        ),
        gazebo,
        wait_for_clock,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "setup_root",
            default_value=PathJoinSubstitution([EnvironmentVariable("HOME"), "clearpath_sim"]),
            description="Directory containing robot1/robot.yaml, robot2/robot.yaml, and so on.",
        ),
        DeclareLaunchArgument(
            "generate", default_value="false", choices=["true", "false"],
            description="Generate Clearpath robot launch files and parameters before spawning.",
        ),
        DeclareLaunchArgument(
            "headless", default_value="false", choices=["true", "false"],
            description="Run Gazebo without the graphical interface.",
        ),
        OpaqueFunction(function=launch_warehouse),
    ])
