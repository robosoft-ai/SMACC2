cmake_minimum_required(VERSION 3.5)
project(sm_multi_ur5_sim)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ros_timer_client REQUIRED)
find_package(smacc2 REQUIRED)
find_package(Boost COMPONENTS thread REQUIRED)
find_package(move_group_interface_client REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  ros_timer_client
  smacc2
  move_group_interface_client
)

include_directories(
  include
  ${smacc2_INCLUDE_DIRS}
  ${move_group_interface_client_INCLUDE_DIRS}
)

add_executable(${PROJECT_NAME}_node
  src/${PROJECT_NAME}/${PROJECT_NAME}_node.cpp
)

target_link_libraries(${PROJECT_NAME}_node
  ${smacc2_LIBRARIES}
  ${ros_timer_client_LIBRARIES}
  ${Boost_LIBRARIES}
  ${move_group_interface_client_LIBRARIES}
)

target_include_directories(${PROJECT_NAME}_node PUBLIC
  ${ros_timer_client_INCLUDE_DIRS}
  ${smacc2_INCLUDE_DIRS}
  ${move_group_interface_client_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}_node
  ${ros_timer_client_LIBRARIES}
  ${smacc2_LIBRARIES}
  ${move_group_interface_client_LIBRARIES})

install(
  DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY
  config
  launch
  rviz
  urdf
  srdf
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  ${PROJECT_NAME}_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
