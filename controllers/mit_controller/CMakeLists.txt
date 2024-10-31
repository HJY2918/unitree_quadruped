cmake_minimum_required(VERSION 3.8)
project(mit_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  control_msgs
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_srvs
)

find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# Add MITController library related compile commands
generate_parameter_library(MITController_parameters
  src/MITController.yaml
  include/mit_controller/validate_MITController_parameters.hpp
)
add_library(
  MITController
  SHARED
  src/MITController.cpp
)
target_include_directories(MITController PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(MITController MITController_parameters)
ament_target_dependencies(MITController ${THIS_PACKAGE_INCLUDE_DEPENDS})
target_compile_definitions(MITController PRIVATE "MITCONTROLLER_BUILDING_DLL")

pluginlib_export_plugin_description_file(
  controller_interface mit_controller.xml)

install(
  TARGETS
  MITController
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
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
  find_package(ament_cmake_gmock REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(hardware_interface REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)

  ament_add_gmock(test_load_MITController test/test_load_MITController.cpp)
  target_include_directories(test_load_MITController PRIVATE include)
  ament_target_dependencies(
    test_load_MITController
    controller_manager
    hardware_interface
    ros2_control_test_assets
  )

  add_rostest_with_parameters_gmock(test_MITController test/test_MITController.cpp ${CMAKE_CURRENT_SOURCE_DIR}/test/MITController_params.yaml)
  target_include_directories(test_MITController PRIVATE include)
  target_link_libraries(test_MITController MITController)
  ament_target_dependencies(
    test_MITController
    controller_interface
    hardware_interface
  )

  add_rostest_with_parameters_gmock(test_MITController_preceeding test/test_MITController_preceeding.cpp ${CMAKE_CURRENT_SOURCE_DIR}/test/MITController_preceeding_params.yaml)
  target_include_directories(test_MITController_preceeding PRIVATE include)
  target_link_libraries(test_MITController_preceeding MITController)
  ament_target_dependencies(
    test_MITController_preceeding
    controller_interface
    hardware_interface
  )
endif()

ament_export_include_directories(
  include
)
ament_export_dependencies(
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)
ament_export_libraries(
  MITController
)

ament_package()
