cmake_minimum_required(VERSION 3.8)
project(ceshi_raoquan)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)

add_executable(raoquan_node
  src/raoquan_node.cpp
)

target_compile_features(raoquan_node PUBLIC cxx_std_17)

ament_target_dependencies(raoquan_node
  rclcpp
  geometry_msgs
  mavros_msgs
)

install(TARGETS
  raoquan_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY docs
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
