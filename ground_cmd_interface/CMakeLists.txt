cmake_minimum_required(VERSION 3.8)
project(ground_cmd_interface)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(park_frame STATIC src/park_frame.cpp)
target_include_directories(park_frame PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(park_frame PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(ground_cmd_interface_node src/ground_cmd_interface_node.cpp)
target_link_libraries(ground_cmd_interface_node park_frame)
ament_target_dependencies(ground_cmd_interface_node rclcpp geometry_msgs nav_msgs tf2 tf2_ros)

install(TARGETS ground_cmd_interface_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_park_frame test/test_park_frame.cpp)
    target_link_libraries(test_park_frame park_frame)
endif()

ament_package()
