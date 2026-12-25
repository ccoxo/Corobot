find_package(rclcpp CONFIG REQUIRED)
find_package(sensor_msgs CONFIG REQUIRED)
find_package(std_srvs CONFIG REQUIRED)

add_library(corobot_ros2 STATIC src/ros2_nodes.cpp)
add_library(corobot::ros2 ALIAS corobot_ros2)
target_compile_features(corobot_ros2 PUBLIC cxx_std_17)
set_target_properties(corobot_ros2 PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(corobot_ros2 PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(corobot_ros2 PUBLIC
    corobot::registry
    rclcpp::rclcpp
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
    std_srvs::std_srvs__rosidl_typesupport_cpp)

add_executable(corobot_ros2_node src/main.cpp)
target_compile_features(corobot_ros2_node PRIVATE cxx_std_17)
set_target_properties(corobot_ros2_node PROPERTIES CXX_EXTENSIONS OFF)
target_link_libraries(corobot_ros2_node PRIVATE corobot::ros2)
if(TARGET corobot_virtual_registration)
    target_link_libraries(corobot_ros2_node PRIVATE corobot_virtual_registration)
endif()

if(MSVC)
    target_compile_options(corobot_ros2 PRIVATE /W4 /permissive- /utf-8)
    target_compile_options(corobot_ros2_node PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(corobot_ros2 PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
    target_compile_options(corobot_ros2_node PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
endif()

if(BUILD_TESTING AND TARGET corobot::virtual_driver)
    add_executable(corobot_ros2_nodes_tests tests/ros2_nodes_tests.cpp)
    target_link_libraries(corobot_ros2_nodes_tests PRIVATE corobot::ros2 corobot::virtual_driver)
    if(MSVC)
        target_compile_options(corobot_ros2_nodes_tests PRIVATE /W4 /permissive- /utf-8)
    else()
        target_compile_options(corobot_ros2_nodes_tests PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
    endif()
    add_test(NAME corobot.ros2.nodes COMMAND corobot_ros2_nodes_tests)
    add_test(NAME corobot.ros2.list COMMAND corobot_ros2_node list)
    set_tests_properties(corobot.ros2.nodes corobot.ros2.list PROPERTIES TIMEOUT 30)
endif()
