# With the library installed:
#
#   cmake -S tools/web_replay -B build/web_replay && cmake --build build/web_replay
#   build/web_replay/web_replay dodge_ball.mjrec docs/live
cmake_minimum_required(VERSION 3.22)
project(web_replay LANGUAGES CXX)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
find_package(mujoco_stage REQUIRED)
add_executable(web_replay web_replay.cpp)
target_link_libraries(web_replay PRIVATE mujoco_stage::mujoco_stage)
