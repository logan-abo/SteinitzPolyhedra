#pragma once

#include "Graphs/Interfaces/PlanarEmbedding.h"
#include "CirclePacking/Interfaces/CirclePacking.h"
#include "DCEL/Interfaces/Face.h"
#include "DCEL/Interfaces/HalfEdge.h"
#include "DCEL/Interfaces/Vertex.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>

using Eigen::Vector3d;

constexpr double tolerance = 1e-9;

inline void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

inline Vector3d position(Vertex* vertex) {
    return Vector3d(vertex->position.data());
}

inline void checkPacking(const CirclePacking& packing, const PlanarEmbedding& graph) {
    const auto& dual = packing.dualCircles();
    check(dual.size() == packing.faces.size(), "Missing dual circle");
    for (size_t i=0 ; i<dual.size() ; i++) {
        auto [x, y, r] = dual[i];
        check(r > 0, "Invalid dual radius");
        for (Vertex* v : packing.faces[i]->vertices()) {
            double distance = std::hypot(x-v->position[0], y-v->position[1]);
            check(std::abs(distance - std::hypot(r, packing.getRadius(v))) < tolerance,
                  "Dual circle is not orthogonal to its incident vertex circle");
        }
    }
    check(packing.vertices.size() == static_cast<size_t>(graph.order()) &&
          packing.edges.size() == static_cast<size_t>(2*graph.size()) &&
          packing.faces.size() == static_cast<size_t>(2 + graph.size() - graph.order()),
          "Packing changed graph counts or violated Euler's formula");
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

inline double checkPolyhedron(const CirclePacking& packing) {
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
    check(2*count == static_cast<int>(packing.edges.size()), "Incorrect edge contact count");
    double centroidError = sum.norm()/count;
    check(centroidError < tolerance, "Springborn contact centroid is off center");

    for (Face* face : packing.faces) {
        auto corners = face->vertices();
        check(corners.size() >= 3, "Degenerate face");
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
