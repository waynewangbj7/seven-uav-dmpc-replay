cmake_minimum_required(VERSION 3.16)
project(x3_cpp_control)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(x3_prediction STATIC src/x3_prediction.cpp)
set_target_properties(x3_prediction PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(x3_prediction PUBLIC cxx_std_17)
target_include_directories(x3_prediction PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")

add_library(x3_prediction_native SHARED
  src/x3_prediction_native.cpp
  src/case1_prediction_native.cpp
  ../case1/cpp_dynamics/dynamics.cpp
)
target_include_directories(x3_prediction_native PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../case1/cpp_dynamics")
target_link_libraries(x3_prediction_native PRIVATE x3_prediction)

add_executable(x3_waypoint src/x3_waypoint.cpp)
target_compile_features(x3_waypoint PRIVATE cxx_std_17)
ament_target_dependencies(x3_waypoint geometry_msgs nav_msgs rclcpp)

add_executable(x3_velocity src/x3_velocity.cpp)
target_compile_features(x3_velocity PRIVATE cxx_std_17)
ament_target_dependencies(x3_velocity geometry_msgs nav_msgs rclcpp)

add_executable(x3_prediction_audit src/x3_prediction_audit.cpp)
target_link_libraries(x3_prediction_audit x3_prediction)
ament_target_dependencies(x3_prediction_audit rclcpp std_msgs)

if(BUILD_TESTING)
  add_executable(x3_prediction_check checks/x3_prediction_check.cpp)
  target_link_libraries(x3_prediction_check PRIVATE x3_prediction)
endif()

install(TARGETS x3_waypoint x3_velocity x3_prediction_audit DESTINATION lib/${PROJECT_NAME})
install(TARGETS x3_prediction_native LIBRARY DESTINATION lib/${PROJECT_NAME})

ament_package()
