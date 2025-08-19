cmake_minimum_required(VERSION 3.8)
project(ros2_qt_control_app)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)

# Find Qt5
find_package(Qt5 REQUIRED COMPONENTS Core Widgets Gui)

# Enable Qt MOC
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

# Include directories
include_directories(
  include
  ${Qt5Core_INCLUDE_DIRS}
  ${Qt5Widgets_INCLUDE_DIRS}
  ${Qt5Gui_INCLUDE_DIRS}
)

# Source files
set(SOURCES
  src/main.cpp
  src/main_window.cpp
  src/map_widget.cpp
)

# Header files that need MOC
set(HEADERS
  include/${PROJECT_NAME}/main_window.hpp
  include/${PROJECT_NAME}/map_widget.hpp
)

# Create executable
add_executable(${PROJECT_NAME}_node ${SOURCES} ${HEADERS})

# Set C++ standard
target_compile_features(${PROJECT_NAME}_node PUBLIC cxx_std_17)

# Link Qt5 libraries
target_link_libraries(${PROJECT_NAME}_node
  Qt5::Core
  Qt5::Widgets
  Qt5::Gui
)

# Link ROS2 dependencies
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp
  rclcpp_action
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  std_msgs
  visualization_msgs
  nav2_msgs
)

# Install executable
install(TARGETS
  ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

# Install config files if any
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
