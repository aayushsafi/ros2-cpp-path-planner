#include "planner/grid_map.hpp"

#include <fstream>
#include <iostream>
#include <utility>

namespace planner {

namespace {   // helpers only visible inside this file
void read_number(std::ifstream& file, int& value) {
    file >> std::ws;
    while (file.peek() == '#') {
        std::string comment;
        std::getline(file, comment);
        file >> std::ws;
    }
    file >> value;
}
}  // namespace

GridMap::GridMap(int width, int height, std::vector<Cell> cells)
    : width_(width), height_(height), cells_(std::move(cells)) {}

bool GridMap::load_pgm(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        std::cerr << "Cannot open " << path << "\n";
        return false;
    }
    std::string magic;
    file >> magic;
    if (magic != "P5") {
        std::cerr << "Not a binary PGM file\n";
        return false;
    }
    int max_value = 0;
    read_number(file, width_);
    read_number(file, height_);
    read_number(file, max_value);
    file.get();

    std::vector<unsigned char> pixels(width_ * height_);
    file.read(reinterpret_cast<char*>(pixels.data()), pixels.size());

    cells_.resize(width_ * height_);
    for (int row = 0; row < height_; ++row) {           // image row 0 = top of the map
        for (int x = 0; x < width_; ++x) {
            unsigned char p = pixels[row * width_ + x];
            Cell c = p < 50 ? Cell::Occupied : p > 250 ? Cell::Free : Cell::Unknown;
            cells_[(height_ - 1 - row) * width_ + x] = c;  // flip so row 0 = bottom
        }
    }
    return true;
}

bool load_yaml(const std::string& path, MapInfo& info) {
    std::ifstream file(path);
    if (!file) {
        std::cerr << "Cannot open " << path << "\n";
        return false;
    }
    std::string line;
    while (std::getline(file, line)) {
        if (line.rfind("resolution:", 0) == 0) info.resolution = std::stod(line.substr(11));
        if (line.rfind("origin:", 0) == 0) {
            size_t a = line.find('['), b = line.find(','), c = line.find(',', b + 1);
            info.origin_x = std::stod(line.substr(a + 1, b - a - 1));
            info.origin_y = std::stod(line.substr(b + 1, c - b - 1));
        }
    }
    return true;
}

}  // namespace planner
