cmake_minimum_required(VERSION 3.20)
project(Corobot VERSION 0.1.0 LANGUAGES CXX)

include(CTest)

option(COROBOT_BUILD_VIRTUAL_DEVICES "Build and register built-in hardware-free virtual drivers" ON)
option(COROBOT_BUILD_ROS2 "Build the native ROS 2 integration nodes and tests" OFF)

# Layer 1 (HAL) & Layer 3 (Control / Registry)
add_subdirectory(hal)
add_subdirectory(registry)

# Layer 2 (Drivers)
if(COROBOT_BUILD_VIRTUAL_DEVICES)
    add_subdirectory(drivers/virtual)
endif()

# Layer 4 (ROS 2 Integration)
if(COROBOT_BUILD_ROS2)
    add_subdirectory(ros2)
endif()

if(BUILD_TESTING)
    add_subdirectory(examples/common)
    add_subdirectory(tests/teleoperation)
endif()
