cmake_minimum_required(VERSION 3.8)
project(composition-test)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(cyphal_bridge REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

add_executable(compositor src/compositor.cpp)
target_include_directories(compositor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_compile_features(compositor PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(compositor rclcpp class_loader rclcpp_components cyphal_bridge)

install(TARGETS compositor
  DESTINATION lib/${PROJECT_NAME})

ament_package()
