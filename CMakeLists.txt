cmake_minimum_required(VERSION 3.8)
project(coconut_ros2)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Python module (ROS-free core + the bridge node)
ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY config description launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/coconut_bridge scripts/fake_robot
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
