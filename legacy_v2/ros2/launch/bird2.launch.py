"""ROS 2 + Gazebo Harmonic launch file of the bird2 ornithopter (port of launch/simple.launch).

    ros2 launch bird2 bird2.launch.py            # Gazebo (paused) + topic bridge
    ros2 launch bird2 bird2.launch.py gui:=true  # ... and the Qt control panel
    ros2 run bird2 flight_simulator_gui          # control panel on its own

Arguments:
    gui:=true            also start the Qt control panel
    world:=simple.sdf    the plain world of the original package instead of the flight field
                         (world:=flight_field.sdf, the default: marked ground, gate, pylons, sky)
    chase:=false         leave the camera of the Gazebo window free; by default it follows the bird
                         from behind (ros2/src/chase_camera_system.cpp)
    chase:=direct        the camera follows the bird model itself instead of the level camera rig
                         (fallback: the picture banks with the bird and shakes a little)

The simulation starts paused, as the ROS 1 launch file did; the "start" button of the control
panel runs it and launches the bird.

The package was first built on ROS 2 Jazzy + Gazebo Harmonic on 2026-12-11 (Ubuntu 24.04 under WSL 2);
the world and chase arguments were added after that build.  See docs/ros2_port_notes.md.
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("bird2")
    package_prefix = get_package_prefix("bird2")
    # The world files are installed side by side; "world" picks one by its file name.
    world_file = PathJoinSubstitution([os.path.join(package_share, "worlds"), LaunchConfiguration("world")])
    bridge_config = os.path.join(package_share, "config", "bridge.yaml")

    # Where gz-sim finds the models (model://bird2, model://flight_field) and the bird2 systems.
    model_path = AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(package_share, "models"))
    plugin_path = AppendEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", os.path.join(package_prefix, "lib"))
    # Read by the chase camera system when the world is loaded: true, false or direct.
    chase_switch = SetEnvironmentVariable("BIRD2_CHASE_CAMERA", LaunchConfiguration("chase"))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        # No "-r": the world starts paused.
        launch_arguments={"gz_args": world_file, "on_exit_shutdown": "true"}.items(),
    )

    # Topics of the bird (commands in, telemetry out) and the simulation clock.
    topic_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="bird2_topic_bridge",
        parameters=[{"config_file": bridge_config}],
        output="screen",
    )

    # World control service, used by the control panel to pause / run the simulation.
    # Both worlds (flight_field.sdf, simple.sdf) are called "default".
    world_control_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="bird2_world_control_bridge",
        arguments=["/world/default/control@ros_gz_interfaces/srv/ControlWorld"],
        output="screen",
    )

    control_panel = Node(
        package="bird2",
        executable="flight_simulator_gui",
        name="flight_simulator_gui",
        parameters=[{"world_name": "default"}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("gui")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="false", description="also start the Qt control panel"),
            DeclareLaunchArgument(
                "world",
                default_value="flight_field.sdf",
                description="world file in share/bird2/worlds: flight_field.sdf or simple.sdf",
            ),
            DeclareLaunchArgument(
                "chase",
                default_value="true",
                description="camera of the Gazebo window: true = follows the bird from behind, "
                "false = free, direct = follows the bird model itself (fallback)",
            ),
            model_path,
            plugin_path,
            chase_switch,
            gazebo,
            topic_bridge,
            world_control_bridge,
            control_panel,
        ]
    )
