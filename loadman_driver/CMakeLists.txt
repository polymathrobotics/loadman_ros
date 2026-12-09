# Copyright (c) 2026-present Polymath Robotics, Inc. All rights reserved
# Proprietary. Any unauthorized copying, distribution, or modification of this software is strictly prohibited.
cmake_minimum_required(VERSION 3.22)
project(loadman_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=switch)
  add_link_options("-Wl,--no-undefined")
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

### Implementation Library
add_library(${PROJECT_NAME} SHARED
  src/loadman_driver.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

### Node
nodl_generate_cpp(
  loadman_driver_node_base
  nodl/loadman_driver_node.nodl.yaml
  RESOURCE_NAME loadman_driver_node
)

add_library(${PROJECT_NAME}_nodelib SHARED
  src/loadman_driver_node.cpp
)
target_link_libraries(${PROJECT_NAME}_nodelib
  PUBLIC
    rclcpp::rclcpp
    rclcpp_components::component
    rclcpp_lifecycle::rclcpp_lifecycle
    std_msgs::std_msgs
  PRIVATE
    axiomatic_adapter::axiomatic_adapter
    ${PROJECT_NAME}
    loadman_driver_node_base
)

rclcpp_components_register_nodes(${PROJECT_NAME}_nodelib "polymath::loadman_driver::LoadmanDriverNode")

add_executable(loadman_driver_node src/main.cpp)
target_link_libraries(loadman_driver_node
  PRIVATE
    axiomatic_adapter::axiomatic_adapter
    ${PROJECT_NAME}
    loadman_driver_node_base
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
)
install(TARGETS loadman_driver_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  ament_auto_find_test_dependencies()

  find_package(Catch2 REQUIRED)
  add_executable(test_loadman_driver test/test_loadman_driver.cpp)
  target_link_libraries(test_loadman_driver Catch2::Catch2WithMain ${PROJECT_NAME})
  ament_add_test(test_loadman_driver
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "$<TARGET_FILE:test_loadman_driver>"
      -r junit
      -o test_results/${PROJECT_NAME}/test_loadman_driver_output.xml
    WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
  )

  nodl_add_conformance_test(test_loadman_driver_node_nodl
    EXECUTABLE loadman_driver_node
    NODE_NAME loadman_driver_node
    NODL_FILE nodl/loadman_driver_node.nodl.yaml
    # source:=tcp connects to the converter when the node configures, and the test has none
    PARAMETERS source:=topic
  )
endif()

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

install(TARGETS ${PROJECT_NAME}_nodelib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_auto_package(
  # INSTALL_TO_SHARE launch config
  USE_SCOPED_HEADER_INSTALL_DIR
)
