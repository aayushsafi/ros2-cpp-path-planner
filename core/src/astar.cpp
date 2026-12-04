#include "planner/astar.hpp"

#include <cmath>
#include <queue>

namespace planner {

std::vector<bool> inflate(const GridMap& map, double robot_radius, double resolution) {
    const int r = static_cast<int>(std::ceil(robot_radius / resolution));
    std::vector<bool> blocked(map.width() * map.height(), false);
    for (int y = 0; y < map.height(); ++y) {
        for (int x = 0; x < map.width(); ++x) {
            if (map.at(x, y) == Cell::Unknown) blocked[map.index(x, y)] = true;
            if (map.at(x, y) != Cell::Occupied) continue;
            for (int dy = -r; dy <= r; ++dy)
                for (int dx = -r; dx <= r; ++dx)
                    if (dx * dx + dy * dy <= r * r && map.inside(x + dx, y + dy))
                        blocked[map.index(x + dx, y + dy)] = true;
        }
    }
    return blocked;
}

namespace {
struct Node {
    double f;
    int index;
    bool operator>(const Node& other) const { return f > other.f; }
};
}  // namespace

PlanResult astar(const std::vector<bool>& blocked, int width, int height, int start, int goal) {
    PlanResult result;
    const int n = width * height;
    std::vector<double> g(n, INFINITY);
    std::vector<int> parent(n, -1);
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;

    auto heuristic = [&](int i) {
        int dx = i % width - goal % width, dy = i / width - goal / width;
        return std::sqrt(double(dx * dx + dy * dy));
    };

    g[start] = 0.0;
    open.push({heuristic(start), start});
    const int moves[8][2] = {{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};

    while (!open.empty()) {
        Node current = open.top();
        open.pop();
        if (current.index == goal) break;
        if (current.f > g[current.index] + heuristic(current.index) + 1e-9) continue;
        ++result.expanded;
        int cx = current.index % width, cy = current.index / width;
        for (const auto& m : moves) {
            int nx = cx + m[0], ny = cy + m[1];
            if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
            int ni = ny * width + nx;
            if (blocked[ni]) continue;
            double step = (m[0] != 0 && m[1] != 0) ? std::sqrt(2.0) : 1.0;
            if (g[current.index] + step < g[ni]) {
                g[ni] = g[current.index] + step;
                parent[ni] = current.index;
                open.push({g[ni] + heuristic(ni), ni});
            }
        }
    }
    if (parent[goal] == -1 && goal != start) return result;   // no path
    for (int i = goal; i != -1; i = parent[i]) result.path.insert(result.path.begin(), i);
    result.length_cells = g[goal];
    return result;
}

}  // namespace planner
