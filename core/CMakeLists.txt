# Physics library of the ornithopter simulator: plain C++17, no ROS, no Gazebo.
#
# Stand-alone (Windows, Linux, macOS):
#     cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
#     cmake --build build
#     ctest --test-dir build --output-on-failure
# It is also pulled in with add_subdirectory() by the ROS 2 build of the package.
cmake_minimum_required(VERSION 3.13)
project(ornithopter_core LANGUAGES CXX)

option(ORNITHOPTER_BUILD_TESTS "Build the unit tests of the physics library" ON)
option(ORNITHOPTER_BUILD_TOOLS "Build the command-line tool ornithopter_cli" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# The library is linked into a Gazebo system (shared object).
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

add_library(ornithopter_core STATIC
  src/json.cpp
  src/airfoil.cpp
  src/surface.cpp
  src/wake.cpp
  src/mechanism.cpp
  src/crank_rocker.cpp
  src/drive.cpp
  src/atmosphere.cpp
  src/airframe.cpp
  src/bird2.cpp
  src/multibody.cpp
  src/wingbeat_log.cpp
  src/aero_logic.cpp
  src/drive_logic.cpp
  src/control_logic.cpp
  src/flight_sim.cpp
)
target_include_directories(ornithopter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(ornithopter_core PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(ornithopter_core PRIVATE /W4)
  target_compile_definitions(ornithopter_core PUBLIC _USE_MATH_DEFINES)
else()
  target_compile_options(ornithopter_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Self-contained executables on Windows/MinGW (no MSYS2 DLLs needed next to them).
function(ornithopter_static_runtime target)
  if(MINGW)
    target_link_options(${target} PRIVATE -static)
  endif()
endfunction()

if(ORNITHOPTER_BUILD_TOOLS)
  add_executable(ornithopter_cli tools/ornithopter_cli.cpp)
  target_link_libraries(ornithopter_cli PRIVATE ornithopter_core)
  ornithopter_static_runtime(ornithopter_cli)
endif()

if(ORNITHOPTER_BUILD_TESTS)
  file(GLOB ORNITHOPTER_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_*.cpp)
  if(ORNITHOPTER_TEST_SOURCES)
    enable_testing()
    add_executable(ornithopter_tests ${ORNITHOPTER_TEST_SOURCES})
    target_link_libraries(ornithopter_tests PRIVATE ornithopter_core)
    target_compile_definitions(ornithopter_tests PRIVATE
      ORNITHOPTER_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/.."
    )
    ornithopter_static_runtime(ornithopter_tests)
    # One CTest entry per suite, so a failure names the area that broke.
    foreach(suite json math airfoil blade_element membrane unsteady mechanism drive control multibody airframe
            wake dynamic_stall atmosphere flight regression)
      add_test(NAME core.${suite} COMMAND ornithopter_tests ${suite}
               WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
    endforeach()
  endif()
endif()

# The package build enters here via add_subdirectory(core). Do not pull Qt or
# ROS into a stand-alone core build, or into projects embedding the library.
if(ORNITHOPTER_ROS STREQUAL "2" AND CMAKE_PROJECT_NAME STREQUAL "ornithopter_sim")
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ros2/gui" "${CMAKE_CURRENT_BINARY_DIR}/flight_lab")
endif()
