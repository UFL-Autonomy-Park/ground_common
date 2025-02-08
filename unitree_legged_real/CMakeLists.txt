cmake_minimum_required(VERSION 3.5)
project(unitree_legged_real)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(unitree_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(
  include/
)

message("-- CMAKE_SYSTEM_PROCESSOR: ${CMAKE_SYSTEM_PROCESSOR}")
if("${CMAKE_SYSTEM_PROCESSOR}" MATCHES "x86_64.*")
  set(ARCH amd64)
else()
  set(ARCH arm64)
endif()
set(EXTRA_LIBS -pthread libunitree_legged_sdk_${ARCH}.so lcm)


set(CMAKE_CXX_FLAGS "-O3")

include_directories(
    include
    ${CMAKE_SOURCE_DIR}/unitree_legged_sdk-master/include
)

link_directories(${CMAKE_SOURCE_DIR}/unitree_legged_sdk-master/lib)

add_executable(twist_sub src/ros2_twist_sub.cpp)
target_link_libraries(twist_sub ${EXTRA_LIBS})
ament_target_dependencies(twist_sub rclcpp geometry_msgs std_msgs unitree_msgs)

add_executable(udp src/ros2_udp.cpp)
target_link_libraries(udp ${EXTRA_LIBS})
ament_target_dependencies(udp rclcpp unitree_msgs geometry_msgs)

add_executable(walk_example src/ros2_walk_example.cpp)
target_link_libraries(walk_example ${EXTRA_LIBS})
ament_target_dependencies(walk_example rclcpp unitree_msgs geometry_msgs)

add_executable(position_example src/ros2_position_example.cpp)
target_link_libraries(position_example ${EXTRA_LIBS})
ament_target_dependencies(position_example rclcpp unitree_msgs geometry_msgs)

add_executable(control_via_keyboard src/ros2_control_via_keyboard.cpp)
target_link_libraries(control_via_keyboard ${EXTRA_LIBS})
ament_target_dependencies(control_via_keyboard rclcpp unitree_msgs geometry_msgs)


install(TARGETS
    twist_sub
    udp
    walk_example
    position_example
    control_via_keyboard
    DESTINATION lib/${PROJECT_NAME}
)

install(
DIRECTORY ${CMAKE_SOURCE_DIR}/unitree_legged_sdk-master/lib/
DESTINATION lib
)

ament_package()
