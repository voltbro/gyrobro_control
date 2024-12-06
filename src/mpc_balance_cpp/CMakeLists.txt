cmake_minimum_required(VERSION 3.23)
project(mpc_balance_cpp)

set(CMAKE_CXX_STANDARD 17)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(include /home/$ENV{USER}/vbcontrol/include)
include_directories(include)

add_subdirectory(/home/$ENV{USER}/vbcontrol ${PROJECT_BINARY_DIR}/build/vbcontrol)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# find_package(osqp REQUIRED)
find_package(OsqpEigen)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(SYSTEM ${EIGEN3_INCLUDE_DIR})

add_executable(mpc_balance_cpp src/mpc_balance_cpp.cpp src/mpccontroller.cpp)
target_include_directories(mpc_balance_cpp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
# add_library(mpc_balance_cpp SHARED src/mpc_balance_cpp.cpp)
# target_compile_definitions(mpc_balance_cpp
#   PRIVATE "MPC_BALANCE_CPP_DLL")

target_compile_features(mpc_balance_cpp PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

ament_target_dependencies(mpc_balance_cpp rclcpp
                          rclcpp_components
                          std_msgs
                          sensor_msgs
                          geometry_msgs
                          std_srvs
                          tf2
                          # cyphal_bridge
                          class_loader)

# rclcpp_components_register_nodes(mpc_balance_cpp "mpc_balance_cpp::MPC_Balance")
# set(node_plugins "${node_plugins}mpc_balance_cpp::MPC_Balance;$<TARGET_FILE:mpc_balance_cpp>\n")

# rclcpp_components_register_nodes(mpc_balance_cpp "mpc_balance_cpp::MPC_Balance")
# ament_export_include_directories(include)
# ament_export_libraries(mpc_balance_cpp)

target_link_libraries(mpc_balance_cpp
              ${std_msgs_TARGETS}
              OsqpEigen::OsqpEigen
              # /usr/local/lib/libOsqpEigen.so.0.8.1
              # /usr/local/lib/libosqp.so
              # ${catkin_LIBRARIES}
              # ${eigen3}
              # ${osqp}
              # /usr/local/lib/libOsqpEigen.so.0.8.1
              # /usr/local/lib/libosqp.so
              vbcontrol)

install(TARGETS mpc_balance_cpp
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
