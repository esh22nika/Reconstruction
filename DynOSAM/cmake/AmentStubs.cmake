# AmentStubs.cmake
# =====================================================================
# Stubs for ROS 2 ament_cmake macros.
# Allows DynOSAM sub-packages to be built without a ROS installation.
# Injected via CMAKE_MODULE_PATH in the top-level superbuild.
# =====================================================================

# ---- Stub: ament_cmake package ----
# These are no-ops that prevent "find_package(ament_cmake REQUIRED)" from failing.
macro(ament_package)
  # no-op stub
endmacro()

macro(ament_export_libraries)
  # no-op stub
endmacro()

macro(ament_export_include_directories)
  # no-op stub
endmacro()

macro(ament_export_dependencies)
  # no-op stub
endmacro()

macro(ament_export_targets)
  # no-op stub
endmacro()

macro(ament_lint_auto_find_test_dependencies)
  # no-op stub
endmacro()

macro(ament_add_gmock)
  # no-op stub
endmacro()

macro(ament_add_gtest)
  # no-op stub
endmacro()

macro(ament_python_install_package)
  # no-op stub
endmacro()

macro(ament_target_dependencies)
  # no-op stub
endmacro()

# ---- Stub: ament_cmake find_package shims ----
# When find_package(ament_cmake REQUIRED) is called, CMake resolves to this file.
# We must mark it as found so REQUIRED does not fail.
set(ament_cmake_FOUND TRUE)
set(ament_cmake_VERSION "stub-1.0.0")

# Stub for ament_index_cpp — used for ament resource indexing, not needed without ROS
set(ament_index_cpp_FOUND TRUE)
set(ament_index_cpp_INCLUDE_DIRS "")
set(ament_index_cpp_LIBRARIES "")
set(ament_index_cpp_TARGETS "")

# Stub for ament_cmake_python
set(ament_cmake_python_FOUND TRUE)

# Stub for ament_cmake_gmock
set(ament_cmake_gmock_FOUND TRUE)

# Stub for ament_lint_auto
set(ament_lint_auto_FOUND TRUE)

# Stub for ROS message packages — these bring in generated message types.
# We provide empty stubs so find_package(std_msgs REQUIRED) succeeds without ROS.
set(std_msgs_FOUND TRUE)
set(std_msgs_INCLUDE_DIRS "")
set(std_msgs_TARGETS "")
set(std_msgs_LIBRARIES "")

set(sensor_msgs_FOUND TRUE)
set(sensor_msgs_INCLUDE_DIRS "")
set(sensor_msgs_TARGETS "")
set(sensor_msgs_LIBRARIES "")

# Stub for rclcpp (ROS 2 C++ client library)
set(rclcpp_FOUND TRUE)
set(rclcpp_INCLUDE_DIRS "")
set(rclcpp_LIBRARIES "")
set(rclcpp_TARGETS "")

# Stub for cv_bridge and image_transport (used in dynosam_nn nodes only)
set(cv_bridge_FOUND TRUE)
set(image_transport_FOUND TRUE)

# Stub for eigen3_cmake_module (just a helper around Eigen3, which is found directly)
set(eigen3_cmake_module_FOUND TRUE)
