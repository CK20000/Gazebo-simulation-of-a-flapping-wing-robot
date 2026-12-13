# v2 sources kept for reference (not built in v3)

These files are the v2 Gazebo Classic / ROS 1 plugins, the v2 Gazebo Harmonic systems, the v2 Qt control
panel and its transports, and the v2 launch / bridge files.  They are written against the v2, bird2-only
physics API (`plugin_logic.hpp`, `params.hpp`, `Bird2Model`), which the v3 core replaced by the generic
airframe description.  v3 drops ROS 1 / Gazebo Classic (Noetic is end-of-life).  The maintained v2 is in
its own folder / repository.

v3 replaces them with one generic Gazebo Harmonic system (`ros2/src/ornithopter_system.cpp`) for any
airframe, the launch file `ros2/launch/ornithopter.launch.py` and the command tool
`ros2/scripts/ornithopter_cmd.py`.  Porting the Qt panel to the v3 topics is listed in RELEASE_NOTES.md.
