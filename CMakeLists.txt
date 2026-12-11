cmake_minimum_required(VERSION 3.8)
project(coconut_ros2)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Python module (ROS-free core + the bridge node)
ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY config description launch meshes rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/coconut_bridge scripts/fake_robot
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # `colcon test` runs the same pytest suite as `make test`
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(coconut_ros2_tests test TIMEOUT 120)
endif()

ament_package()
