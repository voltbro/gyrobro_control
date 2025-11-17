cmake_minimum_required(VERSION 3.23)
project(rl_balance_cpp)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -fPIC)
endif()

set(LIBTORCH_PATH "/home/$ENV{USER}/control/src/rl_balance_cpp/include/libtorch")

set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
set(CMAKE_INSTALL_RPATH "${LIBTORCH_PATH}/lib")
set(CMAKE_PREFIX_PATH "${LIBTORCH_PATH}")
set(CMAKE_PREFIX_RPATH "${LIBTORCH_PATH}/lib")
set(Torch_DIR "${LIBTORCH_PATH}/share/cmake/Torch")

include_directories(include /home/$ENV{USER}/vbcontrol/include)
# add_library(LowPassFilter src/LowPassFilter.cpp)


# add_library(LKF ${VBCONTROL_DIR}/src/LinearKalmanFilter.cpp)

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
# find_package(cyphal_bridge REQUIRED)
find_package(Torch REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_executable(${PROJECT_NAME} src/rl_balance_cpp.cpp)

# add_library(${PROJECT_NAME} SHARED src/lqr_balance_cpp.cpp)
# target_compile_definitions(${PROJECT_NAME}
#   PRIVATE "LQR_BALANCE_CPP_DLL")
target_link_libraries(${PROJECT_NAME}
  ${std_msgs_TARGETS}
  )

add_subdirectory(/home/$ENV{USER}/vbcontrol ${PROJECT_BINARY_DIR}/build/vbcontrol)

ament_target_dependencies(${PROJECT_NAME}
                          rclcpp
                          rclcpp_components
                          std_msgs
                          sensor_msgs
                          geometry_msgs
                          std_srvs
                          tf2
                        #   cyphal_bridge
                          class_loader)
# target_link_libraries(${PROJECT_NAME} PRIVATE Eigen3::Eigen)
# rclcpp_components_register_nodes(${PROJECT_NAME} "lqr_balance_cpp::LQR_Balance")
# set(node_plugins "${node_plugins}${PROJECT_NAME}::LQR_Balance;$<TARGET_FILE:lqr_balance_cpp>\n")

# rclcpp_components_register_nodes(${PROJECT_NAME} "lqr_balance_cpp::LQR_Balance")
# ament_export_include_directories(include)
# ament_export_libraries(${PROJECT_NAME})
target_include_directories(rl_balance_cpp PRIVATE
    ${Torch_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME} vbcontrol)
target_link_libraries(${PROJECT_NAME} "${TORCH_LIBRARIES}")

# install(
#   TARGETS LowPassFilter
#   DESTINATION include/${PROJECT_NAME}
# )

install(TARGETS
  ${PROJECT_NAME}
  DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})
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
    ${PROJECT_NAME}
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
