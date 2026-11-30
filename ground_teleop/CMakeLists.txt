cmake_minimum_required(VERSION 3.8)
project(ground_teleop)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(teleop_mapping STATIC src/teleop_mapping.cpp)
target_include_directories(teleop_mapping PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
set_target_properties(teleop_mapping PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(teleop_node src/teleop_node.cpp)
target_link_libraries(teleop_node teleop_mapping)
ament_target_dependencies(teleop_node rclcpp geometry_msgs sensor_msgs)

install(TARGETS teleop_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_teleop_mapping test/test_teleop_mapping.cpp)
    target_link_libraries(test_teleop_mapping teleop_mapping)
endif()

ament_package()
