cmake_minimum_required(VERSION 3.8)
project(cyphal_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  #add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_compile_definitions(NUNAVUT_SUPPORT_LANGUAGE_OPTION_CAST_FORMAT=2368206204)

set(Boost_USE_STATIC_LIBS OFF)
set(Boost_USE_MULTITHREADED ON)
set(Boost_USE_STATIC_RUNTIME OFF)

find_package(Boost COMPONENTS REQUIRED stacktrace_basic stacktrace_backtrace)

get_filename_component(CYPHAL_DIR "include/libcxxcanard" ABSOLUTE)
message(STATUS "${CMAKE_CURRENT_LIST_DIR} | Using <${CYPHAL_DIR}> as directory of libcxxcanard")
add_subdirectory(${CYPHAL_DIR} ${PROJECT_BINARY_DIR}/build/libcxxcanard)

find_package (Eigen3 3.3 REQUIRED NO_MODULE)

file(GLOB_RECURSE SOURCES "src/*.*")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp_components REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HMIBeeper.msg"
  "msg/HMILed.msg"
  "srv/PowerReset.srv"
  "srv/ResetDrive.srv"
  "srv/Stand.srv"
)

include_directories(translator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/libcxxcanard>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/cyphal_bridge>
  ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  ${Eigen_INCLUDE_DIRS}
  ${CYPHAL_DIR}
  ${COMMON_LIBS_DIR}
  ${Boost_INCLUDE_DIRS}
)
link_libraries(
  libcxxcanard
  Eigen3::Eigen
  ${Boost_STACKTRACE_BASIC_LIBRARY}
  ${Boost_STACKTRACE_BACKTRACE_LIBRARY}
  dl
)
set(COMPILE_FEATS c_std_99 cxx_std_17)
set(AMENT_DEPS rclcpp std_msgs sensor_msgs nav_msgs)

ament_export_dependencies(rosidl_default_runtime)

add_executable(translator ${SOURCES})
target_compile_features(translator PUBLIC ${COMPILE_FEATS})
rosidl_target_interfaces(translator ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(translator ${AMENT_DEPS} rosidl_default_generators "rclcpp" "rclcpp_components")

add_library(translator_node SHARED ${SOURCES})
rosidl_target_interfaces(translator_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
ament_target_dependencies(translator_node ${AMENT_DEPS} rosidl_default_generators "rclcpp" "rclcpp_components")
target_compile_definitions(translator_node PRIVATE "CYPHAL_BRIDGE_DLL")
target_compile_features(translator_node PUBLIC ${COMPILE_FEATS})
rclcpp_components_register_nodes(translator_node "CyphalBridge::BridgeNode")

install(TARGETS libcxxcanard LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})

install(TARGETS translator_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS translator DESTINATION lib/${PROJECT_NAME})

ament_package()
