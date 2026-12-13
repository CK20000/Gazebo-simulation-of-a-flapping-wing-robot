# Qt is optional for headless installs. Build the actual v2 instruments and
# QCustomPlot charts, not a web/CLI replacement. Requires Qt5 built for the same ABI.
option(ORNITHOPTER_BUILD_PANEL "Build the ROS 2 Qt flight lab" ON)
option(ORNITHOPTER_PANEL_TESTS "Build the live Qt/Gazebo integration test" OFF)
if(NOT ORNITHOPTER_BUILD_PANEL)
  return()
endif()
find_package(Qt5 QUIET COMPONENTS Widgets PrintSupport)
if(Qt5_FOUND)
  find_package(QCustomPlot QUIET)
endif()
if(NOT TARGET QCustomPlot::QCustomPlot)
  message(WARNING "Flight lab not built: install qtbase5-dev and libqcustomplot-dev, or disable ORNITHOPTER_BUILD_PANEL")
  return()
endif()
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)

add_library(ornithopter_flight_lab STATIC
  panel_window.cpp panel_window.h panel_instruments.cpp panel_instruments.h
  panel_style.h flight_lab.ui panel_ros.cpp panel_ros.h)
set_target_properties(ornithopter_flight_lab PROPERTIES AUTOMOC ON AUTOUIC ON)
target_include_directories(ornithopter_flight_lab PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(ornithopter_flight_lab PUBLIC
  ornithopter_core Qt5::Widgets Qt5::PrintSupport QCustomPlot::QCustomPlot)
ament_target_dependencies(ornithopter_flight_lab PUBLIC
  rclcpp std_msgs geometry_msgs rosgraph_msgs ros_gz_interfaces)
add_executable(ornithopter_panel main.cpp)
target_link_libraries(ornithopter_panel PRIVATE ornithopter_flight_lab)
install(TARGETS ornithopter_panel RUNTIME DESTINATION lib/ornithopter_sim)

if(ORNITHOPTER_PANEL_TESTS)
  find_package(Qt5 REQUIRED COMPONENTS Test)
  add_executable(ornithopter_panel_check panel_check.cpp)
  target_link_libraries(ornithopter_panel_check PRIVATE ornithopter_flight_lab Qt5::Test)
endif()
