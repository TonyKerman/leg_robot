cmake_minimum_required(VERSION 3.8)
project(leg_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(EtherCAT REQUIRED)

# Try to find ROS2 components if available
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)

# Include directories
include_directories(
    include
    ${ETHERCAT_INCLUDE_DIRS}
)

# Add library for motor control and math operations
add_library(leg_robot_lib
    lib/math_ops.c
    lib/motor_control.c
)

# Link library with EtherCAT
target_link_libraries(leg_robot_lib PUBLIC EtherLab::ethercat pthread m)

# Add executable for EtherCAT node
add_executable(ethercat_node
    src/ethercat_node.cpp
)

# Link executable with our library, ROS2 (if available) and EtherCAT
if(rclcpp_FOUND)
    target_link_libraries(ethercat_node PUBLIC leg_robot_lib rclcpp::rclcpp EtherLab::ethercat pthread m)
else()
    target_link_libraries(ethercat_node PUBLIC leg_robot_lib EtherLab::ethercat pthread m)
endif()

# Install targets
install(TARGETS ethercat_node leg_robot_lib
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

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
