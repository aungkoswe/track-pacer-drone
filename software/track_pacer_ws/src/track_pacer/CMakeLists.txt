cmake_minimum_required(VERSION 3.16)
project(track_pacer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(px4_msgs REQUIRED)

add_executable(pacer_node
  src/pacer_node.cpp
  src/track_geometry.cpp
)
target_include_directories(pacer_node PRIVATE include)
ament_target_dependencies(pacer_node
  rclcpp
  std_msgs
  std_srvs
  px4_msgs
)

install(TARGETS pacer_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

