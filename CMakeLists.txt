cmake_minimum_required(VERSION 3.13)
project(bird2 LANGUAGES CXX)

# One source tree, three ways to build it:
#
#   ROS 1 Noetic + Gazebo Classic 11   (catkin, ROS_VERSION=1)   4 model plugins + Qt GUI
#   ROS 2 + Gazebo Harmonic            (colcon, ROS_VERSION=2)   4 gz-sim systems + Qt GUI
#   no ROS at all                      (plain CMake)             physics library, tools, unit tests
#
# ROS_VERSION is set by the ROS setup script.  -DBIRD2_ROS_VERSION=0|1|2 overrides it.
if(NOT DEFINED BIRD2_ROS_VERSION)
  set(BIRD2_ROS_VERSION "$ENV{ROS_VERSION}")
endif()
if(NOT BIRD2_ROS_VERSION MATCHES "^[12]$")
  set(BIRD2_ROS_VERSION 0)
endif()

option(BIRD2_BUILD_GUI "Build the Qt flight controller GUI (needs Qt5 and QCustomPlot)" ON)
# QCustomPlot: by default the system package is used (Ubuntu: libqcustomplot-dev).  To build it from
# a source folder instead, point QCUSTOMPLOT_DIR (CMake option or environment variable) at the folder
# that contains qcustomplot.h and qcustomplot.cpp.
set(QCUSTOMPLOT_DIR "$ENV{QCUSTOMPLOT_DIR}" CACHE PATH
    "Folder with qcustomplot.h and qcustomplot.cpp; empty = use the installed QCustomPlot library")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# ------------------------------------------------------------------------------------------------
# Locates Qt5 and QCustomPlot.  Sets BIRD2_GUI_READY and the BIRD2_QCUSTOMPLOT_* variables.
# ------------------------------------------------------------------------------------------------
macro(bird2_find_gui_dependencies)
  set(BIRD2_GUI_READY FALSE)
  # What bird2_add_panel uses: where qcustomplot.h is, and either the source file or the library.
  set(BIRD2_QCUSTOMPLOT_INCLUDE "")
  set(BIRD2_QCUSTOMPLOT_SOURCES "")
  set(BIRD2_QCUSTOMPLOT_LINK "")
  if(BIRD2_BUILD_GUI)
    find_package(Qt5 QUIET COMPONENTS Widgets PrintSupport)
    if(QCUSTOMPLOT_DIR AND EXISTS "${QCUSTOMPLOT_DIR}/qcustomplot.cpp" AND EXISTS "${QCUSTOMPLOT_DIR}/qcustomplot.h")
      set(BIRD2_QCUSTOMPLOT_INCLUDE "${QCUSTOMPLOT_DIR}")
      set(BIRD2_QCUSTOMPLOT_SOURCES "${QCUSTOMPLOT_DIR}/qcustomplot.cpp")
    else()
      # The result variables of find_path / find_library must not exist as ordinary variables before
      # the call: CMake would take the existing (empty) value for the answer and not search at all.
      # Ubuntu 24.04 names the Qt 5 library libQCustomPlot.so (libQCustomPlotQt6.so is the Qt 6 one).
      find_path(BIRD2_QCUSTOMPLOT_INCLUDE_DIR qcustomplot.h)
      find_library(BIRD2_QCUSTOMPLOT_LIBRARY NAMES QCustomPlot qcustomplot qcustomplot-qt5)
      if(BIRD2_QCUSTOMPLOT_INCLUDE_DIR AND BIRD2_QCUSTOMPLOT_LIBRARY)
        set(BIRD2_QCUSTOMPLOT_INCLUDE "${BIRD2_QCUSTOMPLOT_INCLUDE_DIR}")
        set(BIRD2_QCUSTOMPLOT_LINK "${BIRD2_QCUSTOMPLOT_LIBRARY}")
      endif()
    endif()
    if(Qt5_FOUND AND BIRD2_QCUSTOMPLOT_INCLUDE AND (BIRD2_QCUSTOMPLOT_SOURCES OR BIRD2_QCUSTOMPLOT_LINK))
      set(BIRD2_GUI_READY TRUE)
      message(STATUS "bird2: control panel with Qt ${Qt5_VERSION}, QCustomPlot from "
                     "${BIRD2_QCUSTOMPLOT_SOURCES}${BIRD2_QCUSTOMPLOT_LINK}")
    else()
      if(BIRD2_ROS_VERSION EQUAL 0)
        set(_bird2_gui_message_level STATUS)   # the plain build is mostly used without Qt
      else()
        set(_bird2_gui_message_level WARNING)
      endif()
      message(${_bird2_gui_message_level}
        "bird2: the control panel is NOT built.  It needs Qt5 (Widgets, PrintSupport) and QCustomPlot: "
        "install qtbase5-dev and libqcustomplot-dev, or set QCUSTOMPLOT_DIR to a folder with qcustomplot.h "
        "and qcustomplot.cpp.  Found: Qt5 '${Qt5_FOUND}', qcustomplot.h in '${BIRD2_QCUSTOMPLOT_INCLUDE_DIR}', "
        "library '${BIRD2_QCUSTOMPLOT_LIBRARY}'.")
    endif()
  endif()
endmacro()

# ------------------------------------------------------------------------------------------------
# The control panel: one Qt window (gui/, layout in src/test1.ui, no ROS inside) and one small
# transport file per way of using it.  bird2_add_panel(<target> <transport source>) builds the
# window with that transport.
#   src/flight_controller_gui.cpp            ROS 1 topics
#   ros2/src/flight_controller_gui_ros2.cpp  ROS 2 topics
#   gui/standalone_main.cpp                  the built-in flight simulator (no ROS, no Gazebo)
# ------------------------------------------------------------------------------------------------
set(BIRD2_PANEL_SOURCES
  ${PROJECT_SOURCE_DIR}/gui/panel_window.cpp
  ${PROJECT_SOURCE_DIR}/gui/panel_window.h
  ${PROJECT_SOURCE_DIR}/gui/panel_instruments.cpp
  ${PROJECT_SOURCE_DIR}/gui/panel_instruments.h
  ${PROJECT_SOURCE_DIR}/gui/panel_style.h
  ${PROJECT_SOURCE_DIR}/src/test1.ui
)

function(bird2_add_panel target transport_source)
  add_executable(${target} ${transport_source} ${BIRD2_PANEL_SOURCES} ${BIRD2_QCUSTOMPLOT_SOURCES})
  # moc for the Qt classes, uic for src/test1.ui (included by the window as "ui_test1.h")
  set_target_properties(${target} PROPERTIES
    AUTOMOC ON
    AUTOUIC ON
    AUTOUIC_SEARCH_PATHS "${PROJECT_SOURCE_DIR}/src"
  )
  target_include_directories(${target} PRIVATE ${PROJECT_SOURCE_DIR}/gui ${BIRD2_QCUSTOMPLOT_INCLUDE})
  target_link_libraries(${target} Qt5::Widgets Qt5::PrintSupport ${BIRD2_QCUSTOMPLOT_LINK})
endfunction()

# The panel on the built-in simulator needs only Qt and the physics library.
function(bird2_add_standalone_panel)
  bird2_add_panel(bird2_panel_standalone gui/standalone_main.cpp)
  target_link_libraries(bird2_panel_standalone ornithopter_core)
endfunction()

# ================================================================================================
if(BIRD2_ROS_VERSION EQUAL 1)
  # ------------------------------------------------------------ ROS 1 Noetic + Gazebo Classic 11
  find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    geometry_msgs
    std_srvs
    gazebo_ros
  )
  find_package(gazebo REQUIRED)

  catkin_package(
    CATKIN_DEPENDS roscpp std_msgs geometry_msgs std_srvs gazebo_ros
  )

  add_subdirectory(core)

  link_directories(${GAZEBO_LIBRARY_DIRS})
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS}")

  # The four model plugins named in models/bird2/model.sdf: thin wrappers around ornithopter_core.
  add_library(flapping_controller SHARED src/flapping_controller.cpp)
  add_library(pitching_controller SHARED src/pitching_controller.cpp src/tail_axis_plugin.cpp)
  add_library(rolling_controller SHARED src/rolling_controller.cpp src/tail_axis_plugin.cpp)
  add_library(lift_drag_plugin SHARED src/lift_drag_plugin.cpp)
  foreach(plugin flapping_controller pitching_controller rolling_controller lift_drag_plugin)
    target_include_directories(${plugin} PRIVATE
      ${PROJECT_SOURCE_DIR}/include
      ${catkin_INCLUDE_DIRS}
      ${GAZEBO_INCLUDE_DIRS}
    )
    target_link_libraries(${plugin} ornithopter_core ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})
    install(TARGETS ${plugin} LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
  endforeach()

  bird2_find_gui_dependencies()
  if(BIRD2_GUI_READY)
    bird2_add_panel(flight_simulator_gui src/flight_controller_gui.cpp)
    target_include_directories(flight_simulator_gui PRIVATE ${catkin_INCLUDE_DIRS})
    target_link_libraries(flight_simulator_gui ${catkin_LIBRARIES})
    bird2_add_standalone_panel()
    install(TARGETS flight_simulator_gui bird2_panel_standalone RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  endif()

  install(DIRECTORY launch worlds models DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

elseif(BIRD2_ROS_VERSION EQUAL 2)
  # ---------------------------------------------------------------- ROS 2 + Gazebo Harmonic (gz-sim 8)
  find_package(ament_cmake REQUIRED)
  # ROS 2 Jazzy ships Gazebo Harmonic through vendor packages; they only extend the search paths.
  find_package(gz_sim_vendor QUIET)
  find_package(gz_plugin_vendor QUIET)
  find_package(gz-sim8 REQUIRED)
  find_package(gz-plugin2 REQUIRED COMPONENTS register)

  enable_testing()
  add_subdirectory(core)

  # The four gz-sim systems named in ros2/models/bird2/model.sdf: thin wrappers around ornithopter_core.
  # The fifth, chase_camera, is named in the world files (ros2/worlds): it only moves the rig that
  # the camera of the Gazebo window follows.
  foreach(system flapping_controller pitching_controller rolling_controller lift_drag chase_camera)
    add_library(bird2_${system}_system SHARED ros2/src/${system}_system.cpp)
    target_include_directories(bird2_${system}_system PRIVATE ${PROJECT_SOURCE_DIR}/ros2/include)
    target_link_libraries(bird2_${system}_system PRIVATE
      ornithopter_core
      gz-sim8::gz-sim8
      gz-plugin2::register
    )
    install(TARGETS bird2_${system}_system LIBRARY DESTINATION lib)
  endforeach()

  bird2_find_gui_dependencies()
  if(BIRD2_GUI_READY)
    find_package(rclcpp REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(ros_gz_interfaces REQUIRED)
    bird2_add_panel(flight_simulator_gui ros2/src/flight_controller_gui_ros2.cpp)
    ament_target_dependencies(flight_simulator_gui rclcpp std_msgs geometry_msgs ros_gz_interfaces)
    bird2_add_standalone_panel()
    install(TARGETS flight_simulator_gui bird2_panel_standalone RUNTIME DESTINATION lib/${PROJECT_NAME})
  endif()

  install(DIRECTORY ros2/launch ros2/config ros2/worlds DESTINATION share/${PROJECT_NAME})
  # The Harmonic model = its own model.sdf / model.config + the meshes shared with the Classic model.
  install(DIRECTORY ros2/models/ DESTINATION share/${PROJECT_NAME}/models)
  install(DIRECTORY models/bird2/meshes DESTINATION share/${PROJECT_NAME}/models/bird2)

  # Lets gz-sim find the systems and the model once the workspace is sourced.
  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/ros2/hooks/bird2.dsv.in")
  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/ros2/hooks/bird2.sh.in")

  ament_package()

else()
  # ---------------------------------------------- no ROS: physics library, command-line tool, tests
  enable_testing()
  add_subdirectory(core)

  # With Qt5 and QCustomPlot on the machine: the control panel on the built-in simulator.
  bird2_find_gui_dependencies()
  if(BIRD2_GUI_READY)
    bird2_add_standalone_panel()
  endif()
endif()
