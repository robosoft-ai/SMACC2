cmake_minimum_required(VERSION 3.5)
project(backward_global_planner)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

find_package(nav2_core)
find_package(nav_msgs)
find_package(nav2_costmap_2d)
find_package(geometry_msgs)
find_package(tf2)
find_package(pluginlib)
find_package(forward_global_planner)
find_package(angles)
find_package(nav_2d_utils)

set(dependencies
  nav2_core
  nav_msgs
  nav2_costmap_2d
  geometry_msgs
  visualization_msgs
  tf2
  pluginlib
  forward_global_planner
  angles
  nav_2d_utils
)

include_directories(include)

add_library(${PROJECT_NAME} SHARED
  src/${PROJECT_NAME}/backward_global_planner.cpp
)

target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")
pluginlib_export_plugin_description_file(nav2_core bgp_plugin.xml)

target_include_directories(${PROJECT_NAME} PUBLIC ${forward_global_planner_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}
  nav2_core::nav2_core
  ${nav_msgs_TARGETS}
  ${nav2_costmap_2d_TARGETS}
  ${geometry_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  tf2::tf2
  pluginlib::pluginlib
  ${forward_global_planner_LIBRARIES}
  angles::angles
  ${nav_2d_utils_TARGETS})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${dependencies})

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES
  bgp_plugin.xml
  DESTINATION share
)

ament_package()
