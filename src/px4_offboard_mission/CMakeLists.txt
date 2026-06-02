cmake_minimum_required(VERSION 3.8)
project(px4_offboard_mission)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)

add_executable(offboard_mission_node
  src/offboard_mission_node.cpp
)

target_compile_features(offboard_mission_node PUBLIC cxx_std_17)

ament_target_dependencies(offboard_mission_node
  rclcpp
  geometry_msgs
  mavros_msgs
)

install(TARGETS
  offboard_mission_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
