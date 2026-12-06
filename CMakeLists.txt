cmake_minimum_required(VERSION 3.5)
project(bobik_bridge)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic )
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# protocol_types.h is owned by bobik_arduino (sibling repository, single source of truth).
# REALPATH: the package may be reached through a workspace symlink (ros_ws/src/bobik_bridge).
get_filename_component(_bridge_dir "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
set(BOBIK_PROTOCOL_DIR "${_bridge_dir}/../bobik_arduino/lib/protocol"
  CACHE PATH "Directory with protocol_types.h from bobik_arduino")
if(NOT EXISTS "${BOBIK_PROTOCOL_DIR}/protocol_types.h")
  message(FATAL_ERROR "protocol_types.h not found in ${BOBIK_PROTOCOL_DIR}; set BOBIK_PROTOCOL_DIR")
endif()

add_executable(bobik_bridge src/bobik_bridge.cpp)
target_include_directories(bobik_bridge PRIVATE "${BOBIK_PROTOCOL_DIR}")

# libzmq must be built with the draft API (RADIO/DISH); it lives in /usr/local.
target_link_libraries(bobik_bridge
  /usr/local/lib/libzmq.so
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)

install(TARGETS
bobik_bridge
  DESTINATION lib/${PROJECT_NAME})

ament_package()
