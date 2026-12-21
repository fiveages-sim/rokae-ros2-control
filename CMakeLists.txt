cmake_minimum_required(VERSION 3.8)
project(rokae_ros2_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Generate symbols for IDE indexer
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(EIGEN3 REQUIRED eigen3)
find_package(ZLIB REQUIRED)

# Create library
add_library(${PROJECT_NAME} SHARED
        src/rokae_hardware.cpp
        src/jodell_gripper.cpp
        src/ag2f90d_gripper.cpp
        src/erg32_gripper.cpp
        src/linkerhand.cpp
        src/shutdown_guard.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
        PRIVATE src
        PRIVATE external/librokae/include
        PRIVATE ${EIGEN3_INCLUDE_DIRS}
)

# Detect architecture and set library path
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
    set(ROKAE_LIB_DIR "aarch64")
else()
    set(ROKAE_LIB_DIR "x86_64")
endif()

# xCore SDK 0.7.1.ar_17: static Linux dependencies, shared by the plugin and guard.
set(ROKAE_SDK_LIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/librokae/lib/Linux/${ROKAE_LIB_DIR}")
set(ROKAE_SDK_LINK_LIBRARIES
        "${ROKAE_SDK_LIB_DIR}/libxCoreSDK.a"
        "${ROKAE_SDK_LIB_DIR}/libxMateModel.a"
        pthread
        rt
        ${CMAKE_DL_LIBS}
        ZLIB::ZLIB
)
target_link_libraries(${PROJECT_NAME} PUBLIC
        ${hardware_interface_TARGETS}
        ${geometry_msgs_TARGETS}
        ${tf2_ros_TARGETS}
        ${std_srvs_TARGETS}
        ${rclcpp_TARGETS}
        ${rclcpp_lifecycle_TARGETS}
        ${pluginlib_TARGETS}
        PRIVATE ${ROKAE_SDK_LINK_LIBRARIES}
)

add_executable(rokae_shutdown_guard src/shutdown_guard_main.cpp)
target_include_directories(rokae_shutdown_guard PRIVATE external/librokae/include ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(rokae_shutdown_guard PRIVATE ${ROKAE_SDK_LINK_LIBRARIES})
install(TARGETS rokae_shutdown_guard RUNTIME DESTINATION lib/${PROJECT_NAME})
add_dependencies(${PROJECT_NAME} rokae_shutdown_guard)

pluginlib_export_plugin_description_file(hardware_interface rokae_ros2_control.xml)

install(
        DIRECTORY include/
        DESTINATION include/${PROJECT_NAME}
)

install(
        TARGETS ${PROJECT_NAME}
        EXPORT export_${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

install(PROGRAMS scripts/return_to_position DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(return_to_position_test test/test_return_to_position.py)
    ament_add_gtest(gravity_orientation_test test/gravity_orientation_test.cpp)
    target_include_directories(gravity_orientation_test PRIVATE src ${EIGEN3_INCLUDE_DIRS})
    ament_add_gtest(erg32_test test/erg32_test.cpp)
    target_include_directories(erg32_test PRIVATE external/librokae/include ${EIGEN3_INCLUDE_DIRS})
    target_link_libraries(erg32_test ${PROJECT_NAME})
    ament_add_gtest(linkerhand_protocol_test test/linkerhand_protocol_test.cpp)
    target_include_directories(linkerhand_protocol_test PRIVATE include)
    ament_add_gtest(linkerhand_interfaces_test test/linkerhand_interfaces_test.cpp)
    target_include_directories(linkerhand_interfaces_test PRIVATE external/librokae/include ${EIGEN3_INCLUDE_DIRS})
    target_link_libraries(linkerhand_interfaces_test ${PROJECT_NAME})
    ament_add_gtest(rokae_fault_test test/rokae_fault_test.cpp)
    target_include_directories(rokae_fault_test PRIVATE src external/librokae/include ${EIGEN3_INCLUDE_DIRS})
    target_link_libraries(rokae_fault_test ${PROJECT_NAME})
    target_compile_definitions(rokae_fault_test PRIVATE
        SHUTDOWN_GUARD_EXECUTABLE="$<TARGET_FILE:rokae_shutdown_guard>")
    add_dependencies(rokae_fault_test rokae_shutdown_guard)
    ament_add_gtest(shutdown_guard_test test/shutdown_guard_test.cpp)
    target_include_directories(shutdown_guard_test PRIVATE src)
    target_link_libraries(shutdown_guard_test ${PROJECT_NAME})
    target_compile_definitions(shutdown_guard_test PRIVATE
        SHUTDOWN_GUARD_EXECUTABLE="$<TARGET_FILE:rokae_shutdown_guard>")
    add_dependencies(shutdown_guard_test rokae_shutdown_guard)
    ament_add_gtest(startup_reset_test test/startup_reset_test.cpp)
    target_include_directories(startup_reset_test PRIVATE src)
    target_link_libraries(startup_reset_test ${PROJECT_NAME})
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(hardware_interface std_srvs geometry_msgs tf2_ros rclcpp rclcpp_lifecycle pluginlib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

ament_package()
