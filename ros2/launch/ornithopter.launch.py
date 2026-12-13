"""Fly any ornithopter model of this package (or your own) in Gazebo Harmonic.

    ros2 launch ornithopter_sim ornithopter.launch.py                       # bird3 in the flight field
    ros2 launch ornithopter_sim ornithopter.launch.py model:=bird2 world:=simple
    ros2 launch ornithopter_sim ornithopter.launch.py model:=mybird model_path:=/path/to/gazebo   # an imported model

Arguments
  model       name of a model folder (model.sdf + airframe.json) on GZ_SIM_RESOURCE_PATH   [bird3]
  model_path  extra folder holding model folders (e.g. the importer's <out>/gazebo)        ['']
  world       flight_field | simple, or a path to a world template with {{MODEL}}            [flight_field]
  height      spawn height [m]                                                               [1.0]
  step        physics step [s]; 0.0005 for wings with passive (sprung) hinges, see
              ornithopter_cli info                                                           [0.001]
  chase       true: the window camera follows the bird                                       [true]
  bridge      true: /clock and /<model>/... through ros_gz_bridge                            [true]
  gui         false: Gazebo server only                                                      [true]
  panel       auto: with Gazebo GUI and bridge if installed; true/false overrides this        [auto]

Then:  ros2 run ornithopter_sim ornithopter_cmd.py --model bird3 start   (see that script for all commands)
"""
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

COMMANDS = [("start", "std_msgs/msg/Bool", "gz.msgs.Boolean", "]"),
            ("frequency", "std_msgs/msg/Float32", "gz.msgs.Float", "]"),
            ("height_hold", "std_msgs/msg/Bool", "gz.msgs.Boolean", "]"),
            ("height_setpoint", "std_msgs/msg/Float32", "gz.msgs.Float", "]"),
            ("sticks", "geometry_msgs/msg/Vector3", "gz.msgs.Vector3d", "]")]
TELEMETRY_FLOAT = ["height", "airspeed", "flap_frequency", "electrical_power", "current", "state_of_charge",
                   "wing_angle", "lift", "thrust", "motor_torque", "frequency_setpoint", "height_setpoint"]
TELEMETRY_VECTOR = ["attitude", "velocity", "acceleration", "moment", "mixer"]


def _setup(context, *args, **kwargs):
    share = get_package_share_directory("ornithopter_sim")
    model = LaunchConfiguration("model").perform(context)
    world = LaunchConfiguration("world").perform(context)
    height = float(LaunchConfiguration("height").perform(context))
    step = float(LaunchConfiguration("step").perform(context))
    chase = LaunchConfiguration("chase").perform(context).lower() == "true"
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    bridge = LaunchConfiguration("bridge").perform(context).lower() == "true"
    model_path = LaunchConfiguration("model_path").perform(context)
    if model_path:
        model_path = str(Path(model_path).expanduser().resolve())
    choice = LaunchConfiguration("panel").perform(context).lower()
    if choice not in ("true", "false", "auto"):
        raise ValueError("panel must be true, false or auto")
    executable = Path(get_package_prefix("ornithopter_sim")) / "lib/ornithopter_sim/ornithopter_panel"
    panel = choice == "true" or (choice == "auto" and bridge and gui and executable.is_file())
    if panel and not bridge:
        raise ValueError("The flight panel requires bridge:=true")
    if panel and not executable.is_file():
        raise RuntimeError("Build the Qt flight lab with qtbase5-dev and libqcustomplot-dev installed")

    template = world if os.path.isfile(world) else os.path.join(share, "worlds", world + ".sdf")
    text = open(template).read().replace("{{MODEL}}", model).replace("{{SPAWN_POSE}}", f"0 0 {height} 0 0 0")
    if abs(step - 0.001) > 1e-12:
        text = text.replace("<max_step_size>0.001</max_step_size>", f"<max_step_size>{step:g}</max_step_size>")
        text = text.replace("<real_time_update_rate>1000</real_time_update_rate>",
                            f"<real_time_update_rate>{1.0 / step:g}</real_time_update_rate>")
    if not chase:
        text = text.replace("<enabled>true</enabled>", "<enabled>false</enabled>")
    world_name = ET.fromstring(text).find("world").attrib["name"]
    world_file = os.path.join(tempfile.mkdtemp(prefix="ornithopter_"), f"{model}_{os.path.basename(template)}")
    with open(world_file, "w") as handle:
        handle.write(text)

    actions = []
    if model_path:
        resource = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
        airframes = os.environ.get("ORNITHOPTER_AIRFRAME_PATH", "")
        actions.append(SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", model_path + (os.pathsep + resource if resource else "")))
        actions.append(SetEnvironmentVariable("ORNITHOPTER_AIRFRAME_PATH", model_path + (os.pathsep + airframes if airframes else "")))
    actions.append(ExecuteProcess(cmd=["gz", "sim", "-r"] + ([] if gui else ["-s"]) + [world_file], output="screen"))
    if bridge:
        # Gazebo is the only clock source. A bidirectional bridge can suppress its global /clock.
        arguments = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
        arguments += [f"/{model}/{name}@{ros}{direction}{gz}" for name, ros, gz, direction in COMMANDS]
        arguments += [f"/{model}/telemetry/{name}@std_msgs/msg/Float32[gz.msgs.Float" for name in TELEMETRY_FLOAT]
        arguments += [f"/{model}/telemetry/{name}@geometry_msgs/msg/Vector3[gz.msgs.Vector3d" for name in TELEMETRY_VECTOR]
        arguments += [f"/{model}/telemetry/height_hold@std_msgs/msg/Bool[gz.msgs.Boolean",
                      f"/{model}/telemetry/wingbeat@std_msgs/msg/String[gz.msgs.StringMsg",
                      f"/world/{world_name}/control@ros_gz_interfaces/srv/ControlWorld"]
        actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=arguments, output="screen"))
    if panel:
        params = {key: ParameterValue(value, value_type=str) for key, value in
                  (("model", model), ("world_name", world_name), ("model_path", model_path))}
        actions.append(Node(package="ornithopter_sim", executable="ornithopter_panel",
                            parameters=[params], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("model", default_value="bird3"),
        DeclareLaunchArgument("model_path", default_value=""),
        DeclareLaunchArgument("world", default_value="flight_field"),
        DeclareLaunchArgument("height", default_value="1.0"),
        DeclareLaunchArgument("step", default_value="0.001"),
        DeclareLaunchArgument("chase", default_value="true"),
        DeclareLaunchArgument("bridge", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("panel", default_value="auto", choices=["true", "false", "auto"],
                              description="Qt flight lab; auto follows gui and bridge, true also works with gui:=false"),
        OpaqueFunction(function=_setup),
    ])
