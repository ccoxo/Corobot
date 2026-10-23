add_executable(corobot_teleoperation_tests tests.cpp
    "${PROJECT_SOURCE_DIR}/examples/mujoco_teleoperation/trajectory_teleoperator.cpp")
target_include_directories(corobot_teleoperation_tests PRIVATE
    "${PROJECT_SOURCE_DIR}/examples/mujoco_teleoperation")
target_link_libraries(corobot_teleoperation_tests PRIVATE corobot_example_teleoperation)
if(MSVC)
    target_compile_options(corobot_teleoperation_tests PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(corobot_teleoperation_tests PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
endif()
add_test(NAME corobot.teleoperation COMMAND corobot_teleoperation_tests)
