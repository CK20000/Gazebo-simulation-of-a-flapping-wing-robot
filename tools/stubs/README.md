# Stub headers for the wrapper syntax check

`tools/stub_compile.py` compiles the Gazebo wrappers with `g++ -fsyntax-only` against the small
headers in this folder.  They declare **only** the parts of the Gazebo Classic 11 / ROS 1 and
Gazebo Harmonic (gz-sim 8) APIs that the wrappers use, with the signatures as the author of the
port understands them.

What the check proves: the wrapper code is valid C++, uses the physics library correctly and is
consistent with these declarations.

What it does not prove: that the declarations match the real headers.  The first real build on a
ROS / Gazebo machine is the actual test; `docs/legacy_v2/ros2_port_notes.md` lists every external API call
so a compile error there can be mapped back quickly.

Nothing in this folder is installed or used by a real build.
