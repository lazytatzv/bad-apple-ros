cmake_minimum_required(VERSION 3.16)
project(bad_apple_ros)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robot_state_publisher REQUIRED)

# ---------------------------------------------------------------------------
# Python package installation
#
# The workspace uses ament_cmake for every package, so the package is built
# as ament_cmake as well.  The node implementations themselves stay in Python
# and are installed through ament_python_install_package.
# ---------------------------------------------------------------------------

ament_python_install_package(${PROJECT_NAME}
  SCRIPTS_DESTINATION lib/${PROJECT_NAME}
)

# ---------------------------------------------------------------------------
# Executables
#
# `ros2 pkg executables` scans <prefix>/lib/<package_name>/, so the entry
# point wrappers are installed there.  They are plain Python scripts that
# import the installed module and call main().
# ---------------------------------------------------------------------------

install(PROGRAMS
  scripts/bad_apple_node
  scripts/bad_apple_ascii
  scripts/bad_apple_audio
  scripts/bad_apple_arm
  scripts/bad_apple_dashboard
  scripts/bad_apple_check
  DESTINATION lib/${PROJECT_NAME}
)

# ---------------------------------------------------------------------------
# Resources
# ---------------------------------------------------------------------------

install(DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

# The video is not part of the repository (it is fetched by
# scripts/fetch_media.sh), so the directory may legitimately be missing.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/media")
  install(DIRECTORY media DESTINATION share/${PROJECT_NAME})
endif()

ament_export_dependencies(ament_cmake_python rclpy)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_common test/test_common.py)
  ament_add_pytest_test(test_arm_kinematics test/test_arm_kinematics.py)
endif()

ament_package()
