cmake_minimum_required(VERSION 3.8)
project(training_control)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_executable(pickup_node src/pickup_node.cpp)
target_compile_features(pickup_node PRIVATE cxx_std_17)
target_include_directories(pickup_node PUBLIC include)
ament_target_dependencies(pickup_node
  rclcpp
  rclcpp_action
  control_msgs
  std_srvs
  std_msgs
  trajectory_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS pickup_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config urdf launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
