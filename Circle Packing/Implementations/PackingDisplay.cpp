#include "../Interfaces/PackingDisplay.h"
#include "../Interfaces/CirclePacking.h"
#include "../../DCEL/Interfaces/DCEL.h"
#include "../../DCEL/Interfaces/Face.h"
#include "../../DCEL/Interfaces/HalfEdge.h"
#include "../../DCEL/Interfaces/Vertex.h"

#include <Eigen/Dense>
#include <cmath>
#include <type_traits>

namespace {

// Planar-GUI wraps a DCEL. The newer CirclePacking inherits from it and
// stores the radii on CircleVertex. Keep that distinction at the input.
template<class Packing>
const DCEL& graphOf(const Packing& packing) {
    if constexpr (std::is_base_of_v<DCEL, Packing>) return packing;
    else return *packing.object;
}

template<class Packing, class V>
double radiusOf(const Packing& packing, V* vertex) {
    if constexpr (std::is_base_of_v<DCEL, Packing>) return packing.getRadius(vertex);
    else return vertex->radius;
}

void addFaceCircle(viewer::Scene& scene, const CirclePacking& packing, Face& face) {
    // The dual circle passes through the contacts along the face boundary.
    // Center the coordinates before fitting so small circles stay accurate.
    const auto edges = face.edges();
    if (edges.size() < 3) return;

    Eigen::MatrixX2d contacts(edges.size(), 2);
    for (std::size_t i = 0; i < edges.size(); ++i) {
        auto* a = edges[i]->origin;
        auto* b = edges[i]->twin->origin;
        const double ra = radiusOf(packing, a), rb = radiusOf(packing, b);
        if (!(ra > 0 && rb > 0)) return;
        for (int k = 0; k < 2; ++k) {
            contacts(i, k) = (rb * a->position[k] + ra * b->position[k]) / (ra + rb);
        }
    }

    const Eigen::RowVector2d mean = contacts.colwise().mean();
    contacts.rowwise() -= mean;
    // 2 p . offset = |p|^2 + constant. Centering cancels the constant
    // in the least-squares solve for non-cyclic polygonal faces.
    const auto qr = contacts.colPivHouseholderQr();
    if (qr.rank() < 2) return;
    const Eigen::RowVector2d offset = qr.solve(contacts.rowwise().squaredNorm()).transpose() / 2;
    const auto center = mean + offset;
    const Eigen::VectorXd distances = (contacts.rowwise() - offset).rowwise().norm();
    const double radius = edges.size() == 3 && face.inradius > 0
        ? face.inradius : distances.mean();
    // Some boundaries (notably an unbounded face) have no common
    // contact circle. Don't draw a ring that cuts through the packing.
    if ((distances.array() - radius).abs().maxCoeff() > 1e-3 * radius) return;
    scene.dual.push_back({center.x(), center.y(), radius});
}

} // namespace

PackingDisplay::PackingDisplay(CirclePacking& packing) : scene(graphOf(packing)) {
    const auto& graph = graphOf(packing);
    for (std::size_t i = 0; i < graph.vertices.size(); ++i) {
        auto& [x, y, r] = scene.planar[i];
        r = radiusOf(packing, graph.vertices[i]);

        // Inverse stereographic projection (Circle::mapAt). The mapped
        // rim lies on the unit sphere in the plane apex . point = 1.
        const double power = x*x + y*y - r*r;
        const double d = power + 1;
        scene.apices.push_back({2*x/d, 2*y/d, (power-1)/d});
    }
    for (auto* face : graph.faces) addFaceCircle(scene, packing, *face);
}
