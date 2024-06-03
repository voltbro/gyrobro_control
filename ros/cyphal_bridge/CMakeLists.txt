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

if(DEFINED ENV{<CYPHAL_DIR>})
    set(CYPHAL_DIR $ENV{CYPHAL_DIR})
else()
    get_filename_component(CYPHAL_DIR
                           "libs/libcyphal"
                           ABSOLUTE)
endif()
message(STATUS "${CMAKE_CURRENT_LIST_DIR} | Using <${CYPHAL_DIR}> as directory of libcyphal")

add_subdirectory(${CYPHAL_DIR} ${PROJECT_BINARY_DIR}/build/libcyphal)

find_package (Eigen3 3.3 REQUIRED NO_MODULE)

file(GLOB_RECURSE SOURCES "src/*.*" "libs/utils.cpp")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HMIBeeper.msg"
  "msg/HMILed.msg"
  "srv/PowerReset.srv"
  "srv/ResetDrive.srv"
  "srv/Stand.srv"
)

add_executable(translator ${SOURCES})
target_include_directories(translator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/cyphal_bridge>
  ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  ${CMAKE_CURRENT_SOURCE_DIR}/libs
  ${Eigen_INCLUDE_DIRS}
  ${CYPHAL_DIR}
  ${COMMON_LIBS_DIR}
  ${Boost_INCLUDE_DIRS}
)
target_compile_features(translator PUBLIC c_std_99 cxx_std_17)
target_link_libraries(translator
  libcxxcanard
  Eigen3::Eigen
  ${Boost_STACKTRACE_BASIC_LIBRARY}
  ${Boost_STACKTRACE_BACKTRACE_LIBRARY}
  dl)

ament_export_dependencies(rosidl_default_runtime)
rosidl_target_interfaces(translator ${PROJECT_NAME} "rosidl_typesupport_cpp")

ament_target_dependencies(translator rclcpp std_msgs sensor_msgs nav_msgs rosidl_default_generators)

install(TARGETS libcxxcanard
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(TARGETS translator
  DESTINATION lib/${PROJECT_NAME})

ament_package()
