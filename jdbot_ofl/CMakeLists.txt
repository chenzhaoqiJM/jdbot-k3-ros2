cmake_minimum_required(VERSION 3.16)
project(jdbot_ofl)
find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(OpenMP REQUIRED)
find_package(yaml-cpp REQUIRED)
set(ros_deps nav2_util rclcpp rclcpp_components rclcpp_lifecycle tf2_ros geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs)
foreach(dep IN LISTS ros_deps)
  find_package(${dep} REQUIRED)
endforeach()

add_library(matcher STATIC third_party/ofl/src/oriented_field_matcher.cpp
  third_party/ofl/src/map_yaml_loader.cpp)
set_target_properties(matcher PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(matcher PUBLIC cxx_std_17)
target_include_directories(matcher PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/ofl/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(matcher PUBLIC ${OpenCV_LIBS} yaml-cpp OpenMP::OpenMP_CXX)
install(TARGETS matcher EXPORT oflTargets ARCHIVE DESTINATION lib)
install(DIRECTORY third_party/ofl/include/ DESTINATION include/${PROJECT_NAME})
install(FILES third_party/ofl/LICENSE DESTINATION share/${PROJECT_NAME}/licenses RENAME OFL-MIT.txt)
ament_export_targets(oflTargets)
ament_export_dependencies(OpenCV OpenMP yaml-cpp)

add_library(jdbot_ofl_component SHARED src/ofl_localizer.cpp)
ament_target_dependencies(jdbot_ofl_component ${ros_deps})
target_link_libraries(jdbot_ofl_component matcher)
target_compile_options(jdbot_ofl_component PRIVATE -Wall -Wextra -Wpedantic)
rclcpp_components_register_node(jdbot_ofl_component
  PLUGIN "jdbot_ofl::Localizer" EXECUTABLE ofl_localizer)
install(TARGETS jdbot_ofl_component LIBRARY DESTINATION lib)
ament_package()
