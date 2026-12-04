#pragma once
#include <string>
#include <vector>

#include "planner/grid_map.hpp"

namespace planner {

// Save map, safety zone, path, start (green) and goal (blue) as a .ppm colour image.
void save_ppm(const std::string& file_name, const GridMap& map, const std::vector<bool>& blocked,
              const std::vector<int>& path, int start, int goal, int scale = 4);

}  // namespace planner
