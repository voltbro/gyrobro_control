cmake_minimum_required(VERSION 3.8)
project(composition-test)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# include_directories(
#   include  #/home/$ENV{USER}/vbcontrol/include ${pid_balance_cpp_INCLUDE_DIRS}

# )

find_package(ament_cmake REQUIRED)
find_package(cyphal_bridge REQUIRED)
# find_package(pid_balance_cpp REQUIRED)
# find_package(lqr_balance_cpp REQUIRED)
find_package(mpc_balance_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
# find_package(std_msgs REQUIRED)
# find_package(sensor_msgs REQUIRED)
# find_package(geometry_msgs REQUIRED)
# find_package(std_srvs REQUIRED)
# find_package(tf2 REQUIRED)
# find_package(Eigen3 REQUIRED)


# include_directories(include /home/$ENV{USER}/control/src/pid_balance_cpp/include ${pid_balance_cpp_INCLUDE_DIRS})

add_executable(compositor src/compositor.cpp)
target_include_directories(compositor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_compile_features(compositor PUBLIC c_std_99 cxx_std_17)

# target_link_libraries(compositor
# pid_balance_cpp
#   )

ament_target_dependencies(compositor rclcpp class_loader rclcpp_components cyphal_bridge mpc_balance_cpp) # std_msgs
# sensor_msgs
# geometry_msgs
# std_srvs
# tf2)

# target_link_libraries(compositor
#   vbcontrol
#   )
# add_subdirectory(/home/$ENV{USER}/vbcontrol ${PROJECT_BINARY_DIR}/build/vbcontrol)



install(TARGETS compositor
  DESTINATION lib/${PROJECT_NAME})

ament_package()
