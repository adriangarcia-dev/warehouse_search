cmake_minimum_required(VERSION 3.8)
project(warehouse_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(navigation REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_executable(warehouse_nav src/warehouse_nav.cpp)

ament_target_dependencies(warehouse_nav rclcpp)
ament_target_dependencies(warehouse_nav geometry_msgs)
ament_target_dependencies(warehouse_nav tf2_ros)
ament_target_dependencies(warehouse_nav geometry_msgs)
ament_target_dependencies(warehouse_nav tf2_geometry_msgs)
ament_target_dependencies(warehouse_nav navigation)
ament_target_dependencies(warehouse_nav vision_msgs)
ament_target_dependencies(warehouse_nav visualization_msgs)
ament_target_dependencies(warehouse_nav sensor_msgs)

install(TARGETS warehouse_nav DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}) # for launch file

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
