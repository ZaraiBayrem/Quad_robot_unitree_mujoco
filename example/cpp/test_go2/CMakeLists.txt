cmake_minimum_required(VERSION 3.16)
project(test_go2)

list(APPEND CMAKE_PREFIX_PATH "/opt/unitree_robotics/lib/cmake")
find_package(unitree_sdk2 REQUIRED)

add_executable(stand_go2 stand_go2.cpp)
target_link_libraries(stand_go2 unitree_sdk2)

add_executable(walk_sequence walk_sequence.cpp)
target_link_libraries(walk_sequence unitree_sdk2)

add_executable(low_level_sequence low_level_sequence.cpp)
target_link_libraries(low_level_sequence unitree_sdk2)

add_executable(stand_only_lowlevel stand_only_lowlevel.cpp)
target_link_libraries(stand_only_lowlevel unitree_sdk2)

add_executable(stairs_sequence stairs_sequence.cpp)
target_link_libraries(stairs_sequence unitree_sdk2)

add_executable(sequence_forward_left sequence_forward_left.cpp)
target_link_libraries(sequence_forward_left unitree_sdk2)

add_executable(sequence_forward_right sequence_forward_right.cpp)
target_link_libraries(sequence_forward_right unitree_sdk2)

set(CMAKE_BUILD_TYPE Release)