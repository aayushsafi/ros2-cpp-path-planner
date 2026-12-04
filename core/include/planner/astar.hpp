#pragma once
#include <vector>

#include "planner/grid_map.hpp"

namespace planner {

// true = the robot's centre may not be in this cell
std::vector<bool> inflate(const GridMap& map, double robot_radius, double resolution);

struct PlanResult {
    std::vector<int> path;   // cell indices from start to goal; empty if no path
    int expanded = 0;        // how many cells A* had to look at
    double length_cells = 0; // path length in cells (multiply by resolution for metres)
};

PlanResult astar(const std::vector<bool>& blocked, int width, int height, int start, int goal);

}  // namespace planner
