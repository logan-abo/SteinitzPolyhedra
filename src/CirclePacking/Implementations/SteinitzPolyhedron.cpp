#include "../Interfaces/SteinitzPolyhedron.h"
#include "../Interfaces/CirclePacking.h"
#include "../../DCEL/Interfaces/HalfEdge.h"
#include "../../DCEL/Interfaces/Vertex.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <functional>
#include <utility>
#include <vector>

using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;

namespace {

// Find the Mobius map z -> (z - offset)/scale whose spherical edge
// contacts have mean zero (Springborn, Theorem 2). Rotations are free.
std::pair<Vector2d, double> springbornTransform(const vector<Vector2d>& points) {
    Vector2d offset = Vector2d::Zero();
    double scale = 1;
    for (int iteration=0 ; iteration<100 ; iteration++) {
        Vector3d sum = Vector3d::Zero();
        Matrix3d hessian = Matrix3d::Zero();
        for (const Vector2d& point : points) {
            Vector2d p = (point - offset)/scale;
            double r2 = p.squaredNorm();
            Vector3d t = Vector3d(2*p.x(), 2*p.y(), r2-1)/(1+r2);
            sum += t;
            hessian += Matrix3d::Identity() - t*t.transpose();
        }
        if (sum.norm() < 1e-13 * points.size()) return {offset, scale};

        // Hyperbolic Newton step in the upper half-space (offset, scale).
        // Limit the distance while far from the conformal barycenter.
        Vector3d step = hessian.ldlt().solve(sum);
        double length = step.norm();
        if (!(length > 0 && std::isfinite(length))) break;
        Vector3d direction = step/length;
        double distance = std::min(length, 0.5);
        double sh = std::sinh(distance);
        scale /= std::cosh(distance) - direction.z()*sh;
        offset += scale*sh*direction.head<2>();
    }
    throw std::runtime_error("Springborn centering did not converge");
}

void projectToSphere(CirclePacking& packing, const Vector2d& offset, double scale) {

    double scaleSquared = scale*scale;
    vector<array<double, 3>> apices;
    for (size_t i=0 ; i<packing.vertices.size() ; i++) {
        Vertex* vertex = packing.vertices[i];
        Vector2d center = Vector2d(vertex->position.data()) - offset;
        double radius = packing.getRadius(vertex);
        double power = center.squaredNorm() - radius*radius;

        // Inverse stereographic projection and polarity in the unit sphere.
        double denominator = power + scaleSquared;
        if (!(denominator > 0 && std::isfinite(denominator))) {
            throw std::runtime_error("Centered vertex disk reaches or exceeds a hemisphere");
        }
        apices.push_back({2*scale*center.x()/denominator,
                          2*scale*center.y()/denominator,
                          (power - scaleSquared)/denominator});
    }

    for (size_t i=0 ; i<packing.vertices.size() ; i++) {
        packing.vertices[i]->relocate(apices[i]);
    }
}

}

SteinitzPolyhedron::SteinitzPolyhedron(CirclePacking& packing) {
    if (packing.dualCircles().empty()) throw std::invalid_argument("Call pack() before projection");
    vector<Vector2d> points;
    for (HalfEdge* edge : packing.edges) {
        if (std::less<HalfEdge*>()(edge->twin, edge)) continue;
        auto contact = packing.tangencyPoint(edge);
        points.emplace_back(contact[0], contact[1]);
    }
    auto [offset, scale] = springbornTransform(points);
    projectToSphere(packing, offset, scale);
}
