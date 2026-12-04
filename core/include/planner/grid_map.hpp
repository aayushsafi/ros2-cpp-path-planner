#pragma once
#include <string>
#include <vector>

namespace planner {

enum class Cell { Free, Occupied, Unknown };

// Metadata from the map's .yaml file.
struct MapInfo {
    double resolution = 0.05;   // metres per cell
    double origin_x = 0.0;      // world position of cell (0, 0)
    double origin_y = 0.0;
};

// A 2D occupancy grid. Row 0 is the BOTTOM of the map, like in ROS.
class GridMap {
public:
    GridMap() = default;
    GridMap(int width, int height, std::vector<Cell> cells);   // build a map in code (for tests)

    bool load_pgm(const std::string& path);                    // load a map saved by map_saver

    int width() const { return width_; }
    int height() const { return height_; }
    bool inside(int x, int y) const { return x >= 0 && y >= 0 && x < width_ && y < height_; }
    Cell at(int x, int y) const { return cells_[y * width_ + x]; }
    int index(int x, int y) const { return y * width_ + x; }

private:
    int width_ = 0;
    int height_ = 0;
    std::vector<Cell> cells_;   // stored bottom row first
};

bool load_yaml(const std::string& path, MapInfo& info);

}  // namespace planner
