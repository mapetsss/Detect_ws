cmake_minimum_required(VERSION 3.8)
project(d_task_follow_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(car_vision_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(d_task_follow_control_node src/d_task_follow_control_node.cpp)
target_include_directories(d_task_follow_control_node PUBLIC include)
ament_target_dependencies(d_task_follow_control_node
  car_vision_msgs
  diagnostic_msgs
  geometry_msgs
  mavros_msgs
  rcl_interfaces
  rclcpp
  std_msgs
  std_srvs
)

install(TARGETS d_task_follow_control_node
  DESTINATION lib/${PROJECT_NAME}
)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/nanodap_mission_trigger
  scripts/radar_localization_manager
  scripts/radar_ready_gate
  scripts/servo_driver_node
  scripts/start_d_task_follow
  scripts/start_d_task_follow.sh
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY systemd/ DESTINATION share/${PROJECT_NAME}/systemd)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_follow_math test/test_follow_math.cpp)
  target_include_directories(test_follow_math PUBLIC include)
  ament_add_pytest_test(test_servo_driver test/test_servo_driver.py)
  ament_add_pytest_test(test_radar_localization_manager test/test_radar_localization_manager.py)
  ament_add_pytest_test(test_radar_ready_gate test/test_radar_ready_gate.py)
  ament_add_pytest_test(test_nanodap_mission_trigger test/test_nanodap_mission_trigger.py)
  ament_add_pytest_test(test_nanodap_trigger_integration test/test_nanodap_trigger_integration.py)
  ament_add_pytest_test(test_autostart_assets test/test_autostart_assets.py)
  add_launch_test(test/test_control_interfaces_launch.py TIMEOUT 30)
  add_launch_test(test/test_mission_flow_launch.py TIMEOUT 45)
  add_launch_test(test/test_radar_safety_launch.py TIMEOUT 30)
  add_launch_test(test/test_reset_monitor_startup_launch.py TIMEOUT 30)
  add_launch_test(test/test_startup_sequence_launch.py TIMEOUT 30)
endif()

ament_package()
