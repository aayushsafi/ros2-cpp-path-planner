// Unit tests: small hand-made maps where we KNOW the right answer.
#include <cmath>
#include <iostream>
#include <string>

#include "planner/astar.hpp"

using namespace planner;

int failures = 0;

void check(bool condition, const std::string& name) {
    std::cout << (condition ? "  PASS  " : "  FAIL  ") << name << "\n";
    if (!condition) ++failures;
}

// Build a map from text: '#' = wall, '.' = free, '?' = unknown. First line = TOP row.
GridMap map_from_text(const std::vector<std::string>& rows) {
    int h = rows.size(), w = rows[0].size();
    std::vector<Cell> cells(w * h);
    for (int r = 0; r < h; ++r)
        for (int x = 0; x < w; ++x) {
            char c = rows[r][x];
            cells[(h - 1 - r) * w + x] = c == '#' ? Cell::Occupied : c == '?' ? Cell::Unknown : Cell::Free;
        }
    return GridMap(w, h, cells);
}

int main() {
    std::cout << "A* planner tests\n";

    // 1. Open space: a straight path of 9 steps
    {
        GridMap map = map_from_text({".........."});
        std::vector<bool> blocked(map.width() * map.height(), false);
        PlanResult r = astar(blocked, map.width(), map.height(), map.index(0, 0), map.index(9, 0));
        check(r.path.size() == 10, "straight line has 10 cells");
        check(std::abs(r.length_cells - 9.0) < 1e-9, "straight line is 9 cells long");
    }

    // 2. Diagonal: 3 steps right, 3 up = 3 diagonal moves = 3 * sqrt(2)
    {
        GridMap map = map_from_text({"....", "....", "....", "...."});
        std::vector<bool> blocked(16, false);
        PlanResult r = astar(blocked, 4, 4, map.index(0, 0), map.index(3, 3));
        check(std::abs(r.length_cells - 3 * std::sqrt(2.0)) < 1e-9, "diagonal length is 3*sqrt(2)");
    }

    // 3. Wall with a gap: the path must go through the gap
    {
        GridMap map = map_from_text({
            ".....",
            "###.#",
            "....."});
        std::vector<bool> blocked(map.width() * map.height());
        for (int y = 0; y < map.height(); ++y)
            for (int x = 0; x < map.width(); ++x)
                blocked[map.index(x, y)] = map.at(x, y) != Cell::Free;
        PlanResult r = astar(blocked, map.width(), map.height(), map.index(0, 0), map.index(0, 2));
        bool through_gap = false;
        for (int i : r.path) if (i == map.index(3, 1)) through_gap = true;
        check(!r.path.empty() && through_gap, "path goes through the gap in the wall");
    }

    // 4. Completely blocked: no path
    {
        GridMap map = map_from_text({".....", "#####", "....."});
        std::vector<bool> blocked(map.width() * map.height());
        for (int i = 0; i < map.width() * map.height(); ++i)
            blocked[i] = map.at(i % map.width(), i / map.width()) != Cell::Free;
        PlanResult r = astar(blocked, map.width(), map.height(), map.index(0, 0), map.index(0, 2));
        check(r.path.empty(), "no path through a closed wall");
    }

    // 5. Inflation: a wall blocks every cell within the robot radius
    {
        GridMap map = map_from_text({".........", "....#....", "........."});
        auto blocked = inflate(map, 0.10, 0.05);            // radius = 2 cells
        check(blocked[map.index(2, 1)], "cell 2 away from the wall is blocked");
        check(!blocked[map.index(1, 1)], "cell 3 away from the wall is free");
    }

    // 6. Goal right next to the start: path of exactly 2 cells, length 1
    {
        GridMap map = map_from_text({"..."});
        std::vector<bool> blocked(3, false);
        PlanResult r = astar(blocked, 3, 1, map.index(0, 0), map.index(1, 0));
        check(r.path.size() == 2, "neighbour goal gives a 2-cell path");
        check(std::abs(r.length_cells - 1.0) < 1e-9, "neighbour goal is 1 cell away");
    }

    std::cout << (failures == 0 ? "All tests passed\n" : "SOME TESTS FAILED\n");
    return failures == 0 ? 0 : 1;
}
