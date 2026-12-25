find_package(nlohmann_json 3.12 CONFIG REQUIRED)

add_library(corobot_virtual_driver STATIC virtual_devices.cpp)
add_library(corobot::virtual_driver ALIAS corobot_virtual_driver)
target_compile_features(corobot_virtual_driver PUBLIC cxx_std_17)
set_target_properties(corobot_virtual_driver PROPERTIES CXX_EXTENSIONS OFF)
target_include_directories(corobot_virtual_driver PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(corobot_virtual_driver PUBLIC corobot::registry PRIVATE nlohmann_json::nlohmann_json)

# 使用 OBJECT 目标确保链接器在各平台上都保留静态自注册单元。
add_library(corobot_virtual_registration OBJECT registration.cpp)
target_compile_features(corobot_virtual_registration PUBLIC cxx_std_17)
target_link_libraries(corobot_virtual_registration PUBLIC corobot::virtual_driver)

if(MSVC)
    target_compile_options(corobot_virtual_driver PRIVATE /W4 /permissive- /utf-8)
    target_compile_options(corobot_virtual_registration PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(corobot_virtual_driver PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
    target_compile_options(corobot_virtual_registration PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
endif()
