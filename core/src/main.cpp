// Command-line planner: ./plan start_x start_y goal_x goal_y [map.yaml map.pgm]
#include <iostream>
#include <string>

#include "planner/astar.hpp"
#include "planner/grid_map.hpp"
#include "planner/image.hpp"

int main(int argc, char** argv) {
    using namespace planner;
    if (argc < 5) {
        std::cerr << "Usage: " << argv[0] << " start_x start_y goal_x goal_y [map.yaml map.pgm]\n";
        return 1;
    }
    const std::string yaml = argc > 6 ? argv[5] : "maps/room_v2.yaml";
    const std::string pgm = argc > 6 ? argv[6] : "maps/room_v2.pgm";
    const double robot_radius = 0.33;

    MapInfo info;
    GridMap map;
    if (!load_yaml(yaml, info) || !map.load_pgm(pgm)) return 1;

    auto to_cell = [&](double wx, double wy) {
        int x = static_cast<int>((wx - info.origin_x) / info.resolution);
        int y = static_cast<int>((wy - info.origin_y) / info.resolution);
        return map.inside(x, y) ? map.index(x, y) : -1;
    };
    int start = to_cell(std::stod(argv[1]), std::stod(argv[2]));
    int goal = to_cell(std::stod(argv[3]), std::stod(argv[4]));
    if (start < 0 || goal < 0) {
        std::cerr << "Start or goal is outside the map\n";
        return 1;
    }

    auto blocked = inflate(map, robot_radius, info.resolution);
    if (blocked[goal]) std::cout << "Goal is inside a wall or safety zone - choose another\n";

    PlanResult result = astar(blocked, map.width(), map.height(), start, goal);
    if (result.path.empty())
        std::cout << "No path found\n";
    else
        std::cout << "Path found: " << result.path.size() << " cells, "
                  << result.length_cells * info.resolution << " m long, "
                  << result.expanded << " cells expanded\n";

    save_ppm("path.ppm", map, blocked, result.path, start, goal);
    std::cout << "Saved path.ppm\n";
    return 0;
}
