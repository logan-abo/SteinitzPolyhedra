#include "Scene.h"
#include "../DCEL/Interfaces/DCEL.h"
#include "../DCEL/Interfaces/HalfEdge.h"
#include "../DCEL/Interfaces/Vertex.h"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <stdexcept>
#include <string_view>
#include <unordered_map>

namespace viewer {

Scene::Scene(const DCEL& graph) {
    std::unordered_map<const Vertex*, std::size_t> index;
    for (const auto* v : graph.vertices) {
        index.emplace(v, planar.size());
        planar.push_back({v->position[0], v->position[1], 0});
    }
    for (const auto* edge : graph.edges) {
        const auto a = index.at(edge->origin);
        const auto b = index.at(edge->twin->origin);
        if (a < b) edges.push_back({a, b});
    }
}

void Scene::project(const DCEL& projected) {
    if (projected.vertices.size() != planar.size()) {
        throw std::invalid_argument("Projected DCEL must have the same vertex order as the packing");
    }
    apices.clear();
    for (const auto* v : projected.vertices) apices.push_back(v->position);
}

namespace {

// Embed the complete page in the executable so export works from any directory.
constexpr std::string_view page =
#include "viewer.html.inc"
;
constexpr std::string_view marker = "__SCENE__";
constexpr auto split = page.find(marker);
static_assert(split != page.npos);

template<class T, std::size_t N>
void writeRows(std::ostream& out, const std::vector<std::array<T, N>>& rows) {
    out << '[';
    bool first = true;
    for (const auto& row : rows) {
        if (!first) out << ',';
        first = false;
        out << '[';
        for (std::size_t i = 0; i < N; ++i) {
            if (!std::isfinite(row[i])) throw std::domain_error("Non-finite viewer coordinate");
            if (i) out << ',';
            out << row[i];
        }
        out << ']';
    }
    out << ']';
}

} // namespace

void Scene::exportHtml(const std::filesystem::path& file) const {
    std::filesystem::create_directories("out");
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open("out" / file.filename());
    out.imbue(std::locale::classic());
    out << std::setprecision(17) << page.substr(0, split);
    out << R"({"planar":)";
    writeRows(out, planar);
    out << R"(,"dual":)";
    writeRows(out, dual);
    out << R"(,"apices":)";
    writeRows(out, apices);
    out << R"(,"edges":)";
    writeRows(out, edges);
    out << R"(,"scale":)" << scale << '}';
    out << page.substr(split + marker.size());
    out.close();
}

void Scene::display() const {
    exportHtml("steinitz.html");
    std::cout << "\nViewer at " << std::filesystem::absolute("out/steinitz.html") << '\n';

    // Only the fixed local filename reaches the launcher. --export never
    // invokes a shell or tries to open a window.
#ifdef _WIN32
    int status = std::system("start \"\" \"out\\steinitz.html\"");
#elif defined(__APPLE__)
    int status = std::system("open out/steinitz.html");
#else
    int status = std::getenv("WSL_DISTRO_NAME")
        ? std::system("explorer.exe \"$(wslpath -w \"$PWD/out/steinitz.html\")\"")
        : std::system("xdg-open out/steinitz.html");
#endif
    if (status != 0) std::cerr << "Open out/steinitz.html in a browser to view it.\n";
}

} // namespace viewer
