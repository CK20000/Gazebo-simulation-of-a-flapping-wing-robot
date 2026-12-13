cmake_minimum_required(VERSION 3.13)
project(ornithopter_sim LANGUAGES CXX)

# One source tree, two ways to build it:
#
#   ROS 2 Jazzy + Gazebo Harmonic   (colcon build, ROS_VERSION=2)   generic gz-sim system + chase camera,
#                                                                    models, worlds, launch, command tool
#   no ROS at all                   (plain CMake)                   physics library, ornithopter_cli, unit tests
#
# ROS_VERSION is set by the ROS setup script; -DORNITHOPTER_ROS=0|2 overrides it.  (v2's ROS 1 / Gazebo
# Classic build is not part of v3: see legacy_v2/README.md.)
if(NOT DEFINED ORNITHOPTER_ROS)
  set(ORNITHOPTER_ROS "$ENV{ROS_VERSION}")
endif()
if(NOT ORNITHOPTER_ROS STREQUAL "2")
  set(ORNITHOPTER_ROS 0)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(ORNITHOPTER_ROS EQUAL 2)
  # ---------------------------------------------------------------- ROS 2 + Gazebo Harmonic (gz-sim 8)
  find_package(ament_cmake REQUIRED)
  find_package(gz_sim_vendor QUIET)
  find_package(gz_plugin_vendor QUIET)
  find_package(gz-sim8 REQUIRED)
  find_package(gz-plugin2 REQUIRED COMPONENTS register)

  set(ORNITHOPTER_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  add_subdirectory(core)

  # ornithopter_system: aerodynamics + drive + control of any airframe.json (named in every model.sdf).
  # ornithopter_chase_camera_system: moves the camera rig of the world files (named in ros2/worlds).
  add_library(ornithopter_system SHARED ros2/src/ornithopter_system.cpp)
  add_library(ornithopter_chase_camera_system SHARED ros2/src/chase_camera_system.cpp)
  foreach(system ornithopter_system ornithopter_chase_camera_system)
    target_include_directories(${system} PRIVATE ${PROJECT_SOURCE_DIR}/ros2/include)
    target_link_libraries(${system} PRIVATE ornithopter_core gz-sim8::gz-sim8 gz-plugin2::register)
    install(TARGETS ${system} LIBRARY DESTINATION lib)
  endforeach()
  install(TARGETS ornithopter_cli RUNTIME DESTINATION lib/${PROJECT_NAME})

  install(DIRECTORY ros2/launch ros2/worlds DESTINATION share/${PROJECT_NAME})
  # Models: every model folder holds model.sdf, model.config, meshes and the airframe.json the system loads.
  install(DIRECTORY ros2/models/ DESTINATION share/${PROJECT_NAME}/models)
  install(DIRECTORY airframes DESTINATION share/${PROJECT_NAME})
  install(PROGRAMS ros2/scripts/ornithopter_cmd.py DESTINATION lib/${PROJECT_NAME})

  # Lets gz-sim find the systems, the models and the airframes once the workspace is sourced.
  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/ros2/hooks/ornithopter_sim.dsv.in")
  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/ros2/hooks/ornithopter_sim.sh.in")

  ament_package()
else()
  # ---------------------------------------------- no ROS: physics library, command-line tool, tests
  enable_testing()
  add_subdirectory(core)
endif()
