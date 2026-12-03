# SPDX-FileCopyrightText: 2025-2026 WIM Inc.
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(plem_msgs)

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

# Every interface file is a type: adding one is adding its file (and its README row).
file(GLOB _interfaces RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS
  msg/*.msg srv/*.srv action/*.action)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${_interfaces}
  DEPENDENCIES
    std_msgs
    geometry_msgs
    builtin_interfaces
    trajectory_msgs
    moveit_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(rclcpp REQUIRED)

  rosidl_get_typesupport_target(_cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
  ament_add_gtest(test_run_policy test/test_run_policy.cpp)
  target_link_libraries(test_run_policy ${_cpp_typesupport} rclcpp::rclcpp)

  # Lets the test import the generated Python package before plem_msgs is installed.
  ament_add_pytest_test(test_run_policy_py test/test_run_policy.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py
    APPEND_LIBRARY_DIRS ${CMAKE_CURRENT_BINARY_DIR})
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
