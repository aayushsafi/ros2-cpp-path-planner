cmake_minimum_required(VERSION 3.16)
project(cpp_planner_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# The planner library lives in ../../core (one source of truth, shared with the unit tests)
set(CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../core)
add_library(planner_lib STATIC ${CORE_DIR}/src/grid_map.cpp ${CORE_DIR}/src/astar.cpp)
target_include_directories(planner_lib PUBLIC ${CORE_DIR}/include)

add_executable(planner_node src/planner_node.cpp)
target_link_libraries(planner_node planner_lib)
ament_target_dependencies(planner_node rclcpp nav_msgs geometry_msgs tf2 tf2_ros)

add_executable(follower_node src/follower_node.cpp)
ament_target_dependencies(follower_node rclcpp nav_msgs geometry_msgs sensor_msgs tf2 tf2_ros)

install(TARGETS planner_node follower_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
