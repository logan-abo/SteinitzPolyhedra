#include "Graphs/Interfaces/SimpleGraph.h"
#include "Graphs/Interfaces/PlanarEmbedding.h"
#include "CirclePacking/Interfaces/CirclePacking.h"
#include "CirclePacking/Interfaces/PackingDisplay.h"
#include "CirclePacking/Interfaces/SteinitzPolyhedron.h"
#include "DCEL/Interfaces/Face.h"
#include "DCEL/Interfaces/HalfEdge.h"
#include "DCEL/Interfaces/Vertex.h"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string_view>

using Eigen::Vector3d;

PlanarEmbedding herschelGraph() {

    SimpleGraph herschel({
      // A, B, C, D, E, F, G, H, I, J, K
        {0, 1, 0, 1, 1, 0, 1, 0, 0, 0, 0}, // A
        {1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0}, // B
        {0, 1, 0, 1, 0, 0, 0, 0, 0, 1, 1}, // C
        {1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0}, // D
        {1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0}, // E
        {0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1}, // F
        {1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0}, // G
        {0, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0}, // H
        {0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1}, // I
        {0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 0}, // J
        {0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0}  // K
    });
    vector<array<double, 3>> enneahedron = {
        {0, 0, 0},
        {-0.5,0.5,0},
        {0, 1, 0},
        {0.5, 0.5, 0},
        {0.5, -0.5, 0},
        {1, 0, 0},
        {-0.5, -0.5, 0},
        {-1, 0, 0},
        {0, -1, 0},
        {-1.5, 0, 0},
        {1.5, 0, 0}
    };

    return PlanarEmbedding(herschel, enneahedron);
}

constexpr double tolerance = 1e-9;

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

Vector3d position(Vertex* vertex) {
    return Vector3d(vertex->position.data());
}

void checkPacking(const CirclePacking& packing, const PlanarEmbedding& graph) {
    check(packing.vertices.size() == 11 && packing.edges.size() == 36 && packing.faces.size() == 9,
          "Expected 11 vertices, 18 edges and 9 faces");
    for (Vertex* vertex : packing.exteriorVertices) {
        check(vertex->leaving->face == packing.exteriorFace, "Broken exterior cycle");
    }
    for (HalfEdge* edge : packing.edges) {
        check(edge->twin->twin == edge && edge->next->origin == edge->twin->origin,
              "Broken half-edge");
    }
    for (int i=0 ; i<graph.order() ; i++) {
        auto neighbors = graph.neighbors(i);
        Vertex* a = packing.vertices[i];
        for (int j=i+1 ; j<graph.order() ; j++) {
            Vertex* b = packing.vertices[j];
            double sum = packing.getRadius(a) + packing.getRadius(b);
            double gap = (position(a) - position(b)).norm()/sum - 1;
            if (std::find(neighbors.begin(), neighbors.end(), j) != neighbors.end()) {
                check(std::abs(gap) < tolerance, "Missing planar tangency");
            } else {
                check(gap > tolerance, "Nonadjacent disks touch or overlap");
            }
        }
    }
}

double checkPolyhedron(const CirclePacking& packing) {
    // Recover the actual contacts from the 3D segments, independently of
    // the planar input to the centering algorithm.
    Vector3d sum = Vector3d::Zero();
    int count = 0;
    for (HalfEdge* edge : packing.edges) {
        if (std::less<HalfEdge*>()(edge->twin, edge)) continue;
        Vector3d a = position(edge->origin);
        Vector3d direction = position(edge->twin->origin) - a;
        double t = -a.dot(direction)/direction.squaredNorm();
        check(t > 0 && t < 1, "Tangency outside edge segment");
        Vector3d contact = a + t*direction;
        check(std::abs(contact.norm() - 1) < tolerance, "Edge misses the unit sphere");
        sum += contact;
        count++;
    }
    check(count == 18, "Expected 18 distinct edge contacts");
    double centroidError = sum.norm()/count;
    check(centroidError < tolerance, "Springborn contact centroid is off center");

    for (Face* face : packing.faces) {
        auto corners = face->vertices();
        check(corners.size() == 4, "Expected a quadrilateral");
        Vector3d normal(face->normal().data());
        Vector3d first = position(corners.front());
        double side = 0;
        for (Vertex* vertex : packing.vertices) {
            double distance = normal.dot(position(vertex) - first);
            if (std::find(corners.begin(), corners.end(), vertex) != corners.end()) {
                check(std::abs(distance) < tolerance, "Nonplanar face");
            } else {
                if (side == 0) side = std::copysign(1.0, distance);
                check(side*distance > tolerance, "Face is not a strict supporting plane");
            }
        }
    }
    return centroidError;
}

// Each permutation exchanges the labels on opposite sides of a mirror.
// The vector between an exchanged pair gives the plane normal.
void checkReflection(const CirclePacking& packing, const std::array<int, 11>& mirror, int paired) {
    auto point = [&](int i) { return position(packing.vertices[i]); };
    Vector3d normal = (point(paired) - point(mirror[paired])).normalized();
    for (int i=0 ; i<11 ; i++) {
        Vector3d reflected = point(i) - 2*normal.dot(point(i))*normal;
        check((reflected - point(mirror[i])).norm() < tolerance, "Missing mirror symmetry");
    }
}

int main(int argc, char** argv) try {
    const bool headless = argc == 2 && std::string_view(argv[1]) == "--headless";
    const bool exporting = argc == 3 && std::string_view(argv[1]) == "--export";
    if (!headless && !exporting && argc != 1) {
        std::cerr << "Usage: " << argv[0] << " [--headless | --export FILE.html]\n";
        return 1;
    }

    PlanarEmbedding graph = herschelGraph();

    // Each choice exercises a different fan removal and normalization.
    int cases = headless ? 9 : 1;
    double maxError = 0;
    for (int i=0 ; i<cases ; i++) {
        CirclePacking packing(graph);
        if (headless) packing.updateExteriorFace(packing.faces.at(i));

        auto vertices = packing.vertices;
        auto edges = packing.edges;
        packing.pack();
        check(vertices == packing.vertices && edges == packing.edges, "Fan changed the original graph");
        checkPacking(packing, graph);

        PackingDisplay view(packing);
        SteinitzPolyhedron polyhedron(packing);
        view.setPolyhedron(packing);
        maxError = std::max(maxError, checkPolyhedron(packing));
        // Labels A through K in the original embedding.
        checkReflection(packing, {0, 3, 2, 1, 6, 7, 4, 5, 8, 10, 9}, 5);
        checkReflection(packing, {0, 6, 8, 4, 3, 5, 1, 7, 2, 9, 10}, 2);

        if (exporting) view.exportHtml(argv[2]);
        else if (!headless) view.display();
    }

    std::cout << "Herschel passed (11 vertices, 18 tangent edges, 9 planar supporting faces, "
              << cases << " exterior choices)\n"
              << "Maximum distance of the contact centroid from zero = " << maxError << '\n';
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
