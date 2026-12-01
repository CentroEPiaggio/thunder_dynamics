cmake_minimum_required(VERSION 3.16)
project(<PACKAGE>)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(DEPENDENCIES
  ament_index_cpp
  control_msgs
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  realtime_tools
  std_msgs
  std_srvs
  trajectory_msgs
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()
find_package(Eigen3 REQUIRED)
find_package(<LIBRARY> REQUIRED)    # the robot library, generated next to this package
find_package(<MESSAGES> REQUIRED)   # messages of the model services and topics, generated next to it

add_library(${PROJECT_NAME} SHARED
  src/controller.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen <LIBRARY>::<LIBRARY>)
# Humble or Jazzy: ros2_control 4.27 (Jazzy) reads interfaces with get_optional(), before with get_value()
if(hardware_interface_VERSION VERSION_GREATER_EQUAL 4.27.0)
  target_compile_definitions(${PROJECT_NAME} PRIVATE THUNDER_GET_OPTIONAL)
endif()
message(STATUS "hardware_interface ${hardware_interface_VERSION}")
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${DEPENDENCIES} <MESSAGES>)

pluginlib_export_plugin_description_file(controller_interface <PACKAGE>.xml)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# generated only with ros_control_generator.gen_test: true
if(BUILD_TESTING AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/test/test_algorithm.cpp)
  find_package(ament_cmake_gtest REQUIRED)
  # the algorithm without ROS: quintic, trajectory, limit check, filter, MACT terms
  ament_add_gtest(test_algorithm test/test_algorithm.cpp)
  target_include_directories(test_algorithm PRIVATE include)
  target_link_libraries(test_algorithm Eigen3::Eigen)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPENDENCIES} Eigen3 <LIBRARY> <MESSAGES>)
ament_package()
