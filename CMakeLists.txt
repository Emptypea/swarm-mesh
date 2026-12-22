cmake_minimum_required(VERSION 3.16)
project(swarm_mesh CXX)
set(CMAKE_CXX_STANDARD 20)  # simulator only; src/ itself is C++17
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
option(SANITIZE "Build with ASan and UBSan" OFF)
add_compile_options(-Wall -Wextra -Wno-unused-parameter)
if(SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all)
  add_link_options(-fsanitize=address,undefined)
endif()

add_library(swarm_mesh src/wire.cpp src/video.cpp src/serial_link.cpp src/mesh_node.cpp src/host_port.cpp)
target_include_directories(swarm_mesh PUBLIC src)
target_compile_features(swarm_mesh PUBLIC cxx_std_17)

enable_testing()
add_executable(tests tests/test_main.cpp)
target_link_libraries(tests swarm_mesh)
add_test(NAME tests COMMAND tests)

add_executable(bench sim/bench.cpp)
target_link_libraries(bench swarm_mesh)
if(UNIX)
  add_executable(live sim/live.cpp)
  target_link_libraries(live swarm_mesh)
endif()

# Used by demo/record.sh to make the video in docs/
add_executable(trace demo/trace.cpp)
target_link_libraries(trace swarm_mesh)
add_executable(gazebo_trace demo/gazebo/trace.cpp)
target_link_libraries(gazebo_trace swarm_mesh)
