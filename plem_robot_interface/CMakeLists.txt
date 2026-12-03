# SPDX-FileCopyrightText: 2025-2026 WIM Inc.
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(plem_robot_interface)

# Robot contract: IRobot / IModeControl / RobotMode / FtRelay / SoftStopChannel.
# Header-only: nothing here has out-of-line members.

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(plem_core REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} INTERFACE
  plem_core::plem_core
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  INCLUDES DESTINATION include/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  # Test doubles (MockRobot, MockModeControl): header-only, installed beside the
  # contract headers so downstream package tests include
  # <plem/robot_interface/test/...> through the exported target. Installed only
  # when BUILD_TESTING is ON (ament_cmake's default); a -DBUILD_TESTING=OFF
  # build installs no test double.
  install(DIRECTORY test/include/ DESTINATION include/${PROJECT_NAME})

  # F/T command word rules + the FtRelay mailbox
  ament_add_gtest(${PROJECT_NAME}_test_ft_relay test/test_ft_relay.cpp)
  target_link_libraries(${PROJECT_NAME}_test_ft_relay ${PROJECT_NAME})

  # Soft-stop mailbox: token CAS, epochs, status round trip
  ament_add_gtest(${PROJECT_NAME}_test_soft_stop_channel test/test_soft_stop_channel.cpp)
  target_link_libraries(${PROJECT_NAME}_test_soft_stop_channel ${PROJECT_NAME})
endif()

ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(plem_core)

ament_export_include_directories(include/${PROJECT_NAME})

ament_package()
