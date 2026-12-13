#include "Graphs/Interfaces/RandomGraph.h"
#include "Graphs/Interfaces/SimpleGraph.h"
#include "CirclePacking/Interfaces/PackingDisplay.h"
#include "CirclePacking/Interfaces/SteinitzPolyhedron.h"
#include "PolyhedronChecks.h"

#include <iostream>
#include <charconv>
#include <string_view>

// This packing used to lose both pentagonal faces and the exterior hexagon.
PlanarEmbedding dualRegressionGraph() {
    vector<vector<int>> adjacency(10, vector<int>(10));
    const int edges[][2] = {
        {0,3}, {0,6}, {0,2}, {1,8}, {1,7}, {1,9}, {2,5}, {2,3}, {2,7},
        {3,6}, {3,5}, {3,4}, {4,5}, {4,8}, {6,9}, {7,8}, {7,9}
    };
    for (const auto& [a, b] : edges) adjacency[a][b] = adjacency[b][a] = 1;
    return PlanarEmbedding(SimpleGraph(adjacency), {
        {-3,-2,0}, {7,0,0}, {-2,0,0}, {-7,0,0}, {-4,6,0},
        {-3,2,0}, {-4,-6,0}, {1,0,0}, {3,6,0}, {3,-6,0}
    });
}

void checkGraph(const PlanarEmbedding& graph, int order) {
    check(graph.order() == order, "Wrong vertex count");
    auto neighbors = graph.adjacencyCopy();
    for (int v=0 ; v<order ; v++) {
        check(graph.degree(v) >= 3, "Degree below three");
        for (int u : neighbors[v]) {
            check(u != v && std::count(neighbors[u].begin(), neighbors[u].end(), v) == 1,
                  "Loop, parallel edge or missing reverse edge");
        }
    }

    // Check 3-connectivity independently of the choice of expansion moves.
    for (int a=0 ; a<order ; a++) {
        for (int b=a+1 ; b<order ; b++) {
            vector<bool> seen(order);
            seen[a] = seen[b] = true;
            int start = 0;
            while (seen[start]) start++;
            vector<int> pending = {start};
            seen[start] = true;
            for (size_t i=0 ; i<pending.size() ; i++) {
                for (int u : neighbors[pending[i]]) {
                    if (seen[u]) continue;
                    seen[u] = true;
                    pending.push_back(u);
                }
            }
            check(static_cast<int>(pending.size()) == order-2, "Separating vertex pair");
        }
    }

    DCEL dcel(graph);
    int exteriorSides = dcel.exteriorFace->numSides();
    for (Face* face : dcel.faces) {
        check(face->numSides() <= exteriorSides, "Exterior face is not a largest face");
    }
    check(order - graph.size() + static_cast<int>(dcel.faces.size()) == 2,
          "Nonplanar cyclic ordering");
}

int main(int argc, char** argv) try {
    bool headless = false;
    const char* exportFile = nullptr;
    int order = 10;
    for (int i=1 ; i<argc ; i++) {
        std::string_view option(argv[i]);
        if (option == "--vertices" && i+1 < argc) {
            std::string_view value(argv[++i]);
            auto result = std::from_chars(value.data(), value.data()+value.size(), order);
            if (result.ec != std::errc{} || result.ptr != value.data()+value.size() || order < 4) {
                throw std::invalid_argument("--vertices requires an integer of at least 4");
            }
        } else if (option == "--headless" && !exportFile) {
            headless = true;
        } else if (option == "--export" && i+1 < argc && !headless) {
            exportFile = argv[++i];
        } else {
            throw std::invalid_argument(
                "Usage: random [--vertices N] [--headless | --export FILE.html]");
        }
    }

    if (headless) {
        try {
            randomGraph(3);
            throw std::runtime_error("Accepted fewer than four vertices");
        } catch (const std::invalid_argument&) {
            // The smallest polyhedral graph is K4.
        }
        auto regression = dualRegressionGraph();
        CirclePacking packing(regression);
        packing.pack();
        checkPacking(packing, regression);
        for (int n : {4, 5, 6, 16, 32}) checkGraph(randomGraph(n), n);
    }

    PlanarEmbedding graph = randomGraph(order);
    checkGraph(graph, order);
    CirclePacking packing(graph);
    auto vertices = packing.vertices;
    auto edges = packing.edges;
    packing.pack();
    check(vertices == packing.vertices && edges == packing.edges, "Fan changed the original graph");
    checkPacking(packing, graph);

    PackingDisplay view(packing);
    SteinitzPolyhedron polyhedron(packing);
    view.setPolyhedron(packing);
    double error = checkPolyhedron(packing);

    if (exportFile) view.exportHtml(exportFile);
    else if (!headless) view.display();

    std::cout << "Random graph passed (" << graph.order() << " vertices, " << graph.size()
              << " tangent edges, " << packing.faces.size() << " planar supporting faces)\n"
              << "Distance of the contact centroid from zero = " << error << '\n';
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
