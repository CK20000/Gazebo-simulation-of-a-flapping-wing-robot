# Physics library of the bird2 ornithopter: plain C++17, no ROS, no Gazebo.
#
# Stand-alone (Windows, Linux, macOS):
#     cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
#     cmake --build build -j 1
#     ctest --test-dir build --output-on-failure
# It is also pulled in with add_subdirectory() by the ROS 1 and ROS 2 builds of the package.
cmake_minimum_required(VERSION 3.13)
project(ornithopter_core LANGUAGES CXX)

option(ORNITHOPTER_BUILD_TESTS "Build the unit tests of the physics library" ON)
option(ORNITHOPTER_BUILD_TOOLS "Build the command-line tool ornithopter_cli" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# The library is linked into Gazebo plugins (shared objects).
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

add_library(ornithopter_core STATIC
  src/airfoil.cpp
  src/surface.cpp
  src/crank_rocker.cpp
  src/drive.cpp
  src/bird2.cpp
  src/multibody.cpp
  src/params.cpp
  src/wingbeat_log.cpp
  src/plugin_logic.cpp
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
  enable_testing()
  add_executable(ornithopter_tests
    tests/test_main.cpp
    tests/test_math.cpp
    tests/test_airfoil.cpp
    tests/test_surface.cpp
    tests/test_drive.cpp
    tests/test_control.cpp
    tests/test_multibody.cpp
    tests/test_bird2.cpp
    tests/test_aero_logic.cpp
    tests/test_params.cpp
    tests/test_flight.cpp
  )
  target_link_libraries(ornithopter_tests PRIVATE ornithopter_core)
  ornithopter_static_runtime(ornithopter_tests)

  # One CTest entry per suite, so a failure names the area that broke.
  foreach(suite math airfoil blade_element membrane unsteady crank_rocker flap_drive control multibody bird2_model
          aero_logic params flight)
    add_test(NAME core.${suite} COMMAND ornithopter_tests ${suite}
             WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR})
  endforeach()
endif()
