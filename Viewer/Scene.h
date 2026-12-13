#pragma once

#include <array>
#include <cstddef>
#include <filesystem>
#include <vector>

class DCEL;

namespace viewer {

using Point = std::array<double, 3>;

// All indices refer to the DCEL's vertex order at capture time.
// A standalone view can contain just a graph or just a projected DCEL.
struct Scene {
    std::vector<Point> planar;  // x, y, radius (zero for a plain graph)
    std::vector<Point> dual;    // x, y, radius
    std::vector<Point> apices;  // x, y, z
    std::vector<std::array<std::size_t, 2>> edges;
    double scale = 0;           // zero selects automatic fitting

    explicit Scene(const DCEL& graph);
    void project(const DCEL& projected);
    void exportHtml(const std::filesystem::path& file) const;
    void display() const;
};

} // namespace viewer
