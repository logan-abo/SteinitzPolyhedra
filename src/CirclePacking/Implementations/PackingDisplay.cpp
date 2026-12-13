#include "../Interfaces/PackingDisplay.h"
#include "../Interfaces/CirclePacking.h"
#include "../../DCEL/Interfaces/DCEL.h"
#include "../../DCEL/Interfaces/Face.h"
#include "../../DCEL/Interfaces/HalfEdge.h"
#include "../../DCEL/Interfaces/Vertex.h"

#include <Eigen/Dense>
#include <cmath>

namespace {

void addFaceCircle(viewer::Scene& scene, const CirclePacking& packing, Face& face) {
    // The dual circle passes through the contacts along the face boundary.
    // Center the coordinates before fitting so small circles stay accurate.
    const auto edges = face.edges();
    if (edges.size() < 3) return;

    Eigen::MatrixX2d contacts(edges.size(), 2);
    for (std::size_t i = 0; i < edges.size(); ++i) {
        auto* a = edges[i]->origin;
        auto* b = edges[i]->twin->origin;
        const double ra = packing.getRadius(a), rb = packing.getRadius(b);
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

PackingDisplay::PackingDisplay(CirclePacking& packing) : scene(packing) {
    for (std::size_t i = 0; i < packing.vertices.size(); ++i) {
        auto& [x, y, r] = scene.planar[i];
        r = packing.getRadius(packing.vertices[i]);

        // Inverse stereographic projection. The mapped rim lies on
        // the unit sphere in the plane apex . point = 1.
        const double power = x*x + y*y - r*r;
        const double d = power + 1;
        scene.apices.push_back({2*x/d, 2*y/d, (power-1)/d});
    }
    for (auto* face : packing.faces) addFaceCircle(scene, packing, *face);
}
