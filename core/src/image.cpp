#include "planner/image.hpp"

#include <fstream>

namespace planner {

void save_ppm(const std::string& file_name, const GridMap& map, const std::vector<bool>& blocked,
              const std::vector<int>& path, int start, int goal, int scale) {
    const int w = map.width(), h = map.height();
    std::vector<unsigned char> rgb(w * h * 3);
    auto pixel = [&](int index) { return &rgb[((h - 1 - index / w) * w + index % w) * 3]; };

    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            unsigned char* p = pixel(map.index(x, y));
            Cell c = map.at(x, y);
            unsigned char r = 255, g = 255, b = 255;                      // free: white
            if (c == Cell::Occupied)              r = g = b = 0;           // wall: black
            else if (c == Cell::Unknown)          r = g = b = 150;         // unknown: grey
            else if (blocked[map.index(x, y)])  { r = 170; g = 220; }      // safety zone: light blue
            p[0] = r; p[1] = g; p[2] = b;
        }
    for (int i : path) { unsigned char* p = pixel(i); p[0] = 220; p[1] = 0; p[2] = 0; }
    { unsigned char* p = pixel(start); p[0] = 0; p[1] = 160; p[2] = 0; }
    { unsigned char* p = pixel(goal);  p[0] = 0; p[1] = 0;   p[2] = 220; }

    std::ofstream out(file_name, std::ios::binary);
    out << "P6\n" << w * scale << " " << h * scale << "\n255\n";
    for (int y = 0; y < h * scale; ++y)
        for (int x = 0; x < w * scale; ++x)
            out.write(reinterpret_cast<char*>(&rgb[((y / scale) * w + x / scale) * 3]), 3);
}

}  // namespace planner
