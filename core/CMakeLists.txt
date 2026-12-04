cmake_minimum_required(VERSION 3.16)
project(cpp_planner CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The planner as a library: used by the command-line tool, the tests, and later the ROS 2 node.
add_library(planner_lib src/grid_map.cpp src/astar.cpp src/image.cpp)
target_include_directories(planner_lib PUBLIC include)
target_compile_options(planner_lib PRIVATE -Wall -Wextra)

add_executable(plan src/main.cpp)
target_link_libraries(plan PRIVATE planner_lib)

enable_testing()
add_executable(test_astar test/test_astar.cpp)
target_link_libraries(test_astar PRIVATE planner_lib)
add_test(NAME astar_tests COMMAND test_astar)
