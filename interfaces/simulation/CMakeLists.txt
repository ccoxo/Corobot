find_package(Java 17 REQUIRED COMPONENTS Runtime)
find_package(Python3 3.12 REQUIRED COMPONENTS Interpreter Development)
find_package(SWIG 4.1 REQUIRED)
if(NOT EXISTS "${COROBOT_FASTDDSGEN_JAR}")
    message(FATAL_ERROR "Set COROBOT_FASTDDSGEN_JAR to the Fast DDS-Gen 4.3.0 jar")
endif()
set(simulation_generated "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(MAKE_DIRECTORY "${simulation_generated}")
set(generator_command "${Java_JAVA_EXECUTABLE}")
if(MSVC)
    # 预处理器也必须读取 UTF-8，否则中文注释可能吞并下一行 IDL 声明。
    set(generator_command "${CMAKE_COMMAND}" -E env "CL=$ENV{CL} /utf-8" "${Java_JAVA_EXECUTABLE}")
endif()
execute_process(
    COMMAND ${generator_command} -jar "${COROBOT_FASTDDSGEN_JAR}"
            -replace -python -d "${simulation_generated}" Simulation.idl
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    RESULT_VARIABLE generation_result)
if(NOT generation_result EQUAL 0)
    message(FATAL_ERROR "Fast DDS-Gen failed to generate Simulation.idl")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS Simulation.idl)
add_subdirectory("${simulation_generated}" generated-build)
add_library(corobot::simulation_types ALIAS Simulation)
