cmake_minimum_required(VERSION 3.8)
project(pid_balance_cpp)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -fPIC)
endif()

include_directories(include /home/$ENV{USER}/vbcontrol/include ${colcon_INCLUDE_DIRS})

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
find_package(cyphal_bridge REQUIRED)


# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
# add_executable(pid_balance_cpp src/pid_balance_cpp.cpp)
add_library(pid_balance_cpp SHARED src/pid_balance_cpp.cpp)
target_compile_definitions(pid_balance_cpp
  PRIVATE "PID_BALANCE_CPP_DLL")
target_link_libraries(pid_balance_cpp
  ${std_msgs_TARGETS}
  )

ament_target_dependencies(pid_balance_cpp
    rclcpp
    rclcpp_components
    std_msgs
    sensor_msgs
    geometry_msgs
    std_srvs
    tf2
    cyphal_bridge
    class_loader)
rclcpp_components_register_nodes(pid_balance_cpp "pid_balance_cpp::PID_Balance")
set(node_plugins "${node_plugins}pid_balance_cpp::PID_Balance;$<TARGET_FILE:pid_balance_cpp>\n")

# Common compilation
# target_compile_features(pid_balance_cpp PUBLIC ${COMPILE_FEATS})
# rosidl_target_interfaces(pid_balance_cpp ${PROJECT_NAME} "rosidl_typesupport_cpp")
# ament_target_dependencies(pid_balance_cpp ${AMENT_DEPS} "rclcpp_components")
# Library compilation
# target_compile_definitions(pid_balance_cpp PRIVATE "PID_BALANCE_CPP_DLL")
# Library export
rclcpp_components_register_nodes(pid_balance_cpp "pid_balance_cpp::PID_Balance")
ament_export_include_directories(include)
ament_export_libraries(pid_balance_cpp)

target_link_libraries(pid_balance_cpp
  vbcontrol
  )
add_subdirectory(/home/$ENV{USER}/vbcontrol ${PROJECT_BINARY_DIR}/build/vbcontrol)


# target_link_libraries(pid_balance_cpp PRIVATE Eigen3::Eigen)




# install(
#   TARGETS LowPassFilter
#   DESTINATION include/${PROJECT_NAME}
# )

install(TARGETS
  pid_balance_cpp
  DESTINATION include/${PROJECT_NAME})
install(TARGETS pid_balance_cpp DESTINATION lib/${PROJECT_NAME})
# install(
#   TARGETS ${PROJECT_NAME}
#   ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#   RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
# )
# install(
#   DIRECTORY include/${PROJECT_NAME}
#   DESTINATION include/${PROJECT_NAME}
# )
# install(TARGETS
#   DESTINATION lib/${PROJECT_NAME}
#   PUBLIC_HEADER DESTINATION include/${PROJECT_NAME}/
#   )

# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION include/${PROJECT_NAME}
#   FILES_MATCHING PATTERN "*.hpp"
#   PATTERN ".git" EXCLUDE)
# install(
#   DIRECTORY include/
#   DESTINATION include
# )

install(TARGETS
    pid_balance_cpp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
