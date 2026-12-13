#include "../Interfaces/SteinitzPolyhedron.h"
#include "../Interfaces/CirclePacking.h"
#include "../../DCEL/Interfaces/Face.h"
#include "../../DCEL/Interfaces/HalfEdge.h"
#include "../../DCEL/Interfaces/Vertex.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

using Eigen::Matrix3Xd;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::VectorXd;

namespace {

// Columns are (x, y, radius), first for vertices, then for faces.
// A fan guarantees tangencies, but a polygon also needs one circle
// orthogonal to all its vertex circles for the apices to be coplanar.
void refinePacking(Matrix3Xd& circles, int vertexCount,
                   const vector<std::pair<int, int>>& contacts) {

    MatrixXd jacobian = MatrixXd::Zero(contacts.size(), circles.size());
    VectorXd error(contacts.size());

    for (int iteration=0 ; iteration<30 ; iteration++) {
        double worst = 0;
        int row = 0;
        for (auto [i, j] : contacts) {
            Vector2d delta = circles.col(i).head<2>() - circles.col(j).head<2>();
            double distance = delta.norm();
            double a = circles(2, i);
            double b = circles(2, j);
            bool orthogonal = j >= vertexCount;
            double target = orthogonal ? std::hypot(a, b) : a+b;

            if (!(distance > 0 && a > 0 && b > 0 && std::isfinite(distance + target))) {
                throw std::runtime_error("Degenerate circle packing");
            }

            error[row] = distance - target;
            worst = std::max(worst, std::abs(error[row]) / target);

            jacobian.block<1, 2>(row, 3*i) = delta.transpose() / distance;
            jacobian.block<1, 2>(row, 3*j) = -delta.transpose() / distance;
            jacobian(row, 3*i+2) = orthogonal ? -a/target : -1;
            jacobian(row, 3*j+2) = orthogonal ? -b/target : -1;
            row++;
        }

        if (worst < 1e-13) return;

        // The six Mobius freedoms leave this system underdetermined.
        // Take the smallest Newton step and keep all radii positive.
        VectorXd step = jacobian.completeOrthogonalDecomposition().solve(-error);
        Eigen::Map<const Matrix3Xd> change(step.data(), 3, circles.cols());
        double fraction = 1;
        for (int i=0 ; i<circles.cols() ; i++) {
            if (change(2, i) < 0) {
                fraction = std::min(fraction, -0.8*circles(2, i)/change(2, i));
            }
        }
        circles += fraction*change;
    }
    throw std::runtime_error("Could not fit orthogonal face circles");
}

// Orthogonality makes the incident vertices coplanar. For a supporting
// plane, every other vertex must lie strictly on the same side. In planar
// coordinates the sign reverses for the exterior (complementary) disk.
void checkFaceCircles(const CirclePacking& packing, const Matrix3Xd& circles) {
    int f = packing.vertices.size();
    for (Face* face : packing.faces) {
        auto corners = face->vertices();
        for (size_t i=0 ; i<packing.vertices.size() ; i++) {
            if (std::find(corners.begin(), corners.end(), packing.vertices[i]) != corners.end()) continue;

            double distance = (circles.col(i) - circles.col(f)).head<2>().norm();
            double target = std::hypot(circles(2, i), circles(2, f));
            if (!(face->isExterior ? distance < target : distance > target)) {
                throw std::runtime_error("Face circle does not give a supporting plane");
            }
        }
        f++;
    }
}

// Find the Mobius map z -> (z - offset)/scale whose spherical edge
// contacts have mean zero (Springborn, Theorem 2). Rotations are free.
std::pair<Vector2d, double> springbornTransform(const Matrix3Xd& circles, int vertexCount,
                                              const vector<std::pair<int, int>>& contacts) {
    vector<Vector2d> points;
    for (auto [i, j] : contacts) {
        // Each original edge occurs once. Skip vertex-face incidences.
        if (j >= vertexCount) continue;
        double a = circles(2, i);
        double b = circles(2, j);
        points.push_back((b*circles.col(i).head<2>() + a*circles.col(j).head<2>()) / (a+b));
    }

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

void projectToSphere(CirclePacking& packing, const Matrix3Xd& circles,
                     const Vector2d& offset, double scale) {

    double scaleSquared = scale*scale;
    vector<array<double, 3>> apices;
    for (size_t i=0 ; i<packing.vertices.size() ; i++) {
        Vector2d center = circles.col(i).head<2>() - offset;
        double radius = circles(2, i);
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

    int vertexCount = packing.vertices.size();
    if (vertexCount < 4 || packing.faces.size() < 4) {
        throw std::invalid_argument("Expected a polyhedral graph");
    }
    Matrix3Xd circles(3, vertexCount + packing.faces.size());
    unordered_map<Vertex*, int> index;
    for (int i=0 ; i<vertexCount ; i++) {
        Vertex* vertex = packing.vertices[i];
        index[vertex] = i;
        circles.col(i) << vertex->position[0], vertex->position[1], packing.getRadius(vertex);
    }

    // Start each face circle at the mean of its boundary contact points.
    vector<std::pair<int, int>> contacts;
    int f = vertexCount;
    for (Face* face : packing.faces) {
        vector<Vector2d> points;
        Vector2d center = Vector2d::Zero();
        for (HalfEdge* edge : face->edges()) {
            int i = index.at(edge->origin);
            int j = index.at(edge->twin->origin);
            if (i < j) contacts.emplace_back(i, j);
            contacts.emplace_back(i, f);

            auto point = packing.tangencyPoint(edge);
            points.emplace_back(point[0], point[1]);
            center += points.back();
        }

        center /= points.size();
        double radius = 0;
        for (const Vector2d& point : points) radius += (point - center).norm();
        circles.col(f) << center, radius/points.size();
        f++;
    }

    if (!packing.exteriorFace) throw std::invalid_argument("Missing exterior face");
    refinePacking(circles, vertexCount, contacts);
    checkFaceCircles(packing, circles);
    auto [offset, scale] = springbornTransform(circles, vertexCount, contacts);
    projectToSphere(packing, circles, offset, scale);
}
