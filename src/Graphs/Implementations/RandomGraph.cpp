#include "../Interfaces/RandomGraph.h"
#include "../Interfaces/SimpleGraph.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace {

// Each boundary is cyclic. Its orientation is immaterial.
using Boundary = vector<int>;
using Faces = vector<Boundary>;

int choose(const vector<int>& choices, std::random_device& random) {
    return choices[std::uniform_int_distribution<size_t>(0, choices.size()-1)(random)];
}

// Undo a Y-to-delta reduction. A rim edge that was already present before
// the reduction survives, since the reduction merged the parallel copies.
void deltaToY(Faces& faces, int index, const vector<int>& degree, std::random_device& random) {
    int center = degree.size();
    Boundary triangle = faces[index];
    faces.erase(faces.begin() + index);

    // At a cubic corner at least one incident rim edge must survive.
    array<bool, 3> keep;
    for (bool& edge : keep) edge = std::bernoulli_distribution{}(random);
    for (int i=0 ; i<3 ; i++) {
        int previous = (i+2)%3;
        if (degree[triangle[i]] == 3 && !keep[previous] && !keep[i]) {
            keep[std::bernoulli_distribution{}(random) ? previous : i] = true;
        }
    }

    for (int i=0 ; i<3 ; i++) {
        int a = triangle[i], b = triangle[(i+1)%3];
        if (keep[i]) {
            faces.push_back({a, b, center});
            continue;
        }
        // The neighboring face now runs along two spokes instead of ab.
        for (Boundary& face : faces) {
            auto it = std::find(face.begin(), face.end(), a);
            if (it == face.end()) continue;
            size_t j = it - face.begin();
            if (face[(j+1)%face.size()] == b) face.insert(it+1, center);
            else if (face[(j+face.size()-1)%face.size()] == b) face.insert(it, center);
            else continue;
            break;
        }
    }
}

// Undo a delta-to-Y reduction. Restore the degree-two vertices suppressed
// on two or three spokes, then replace the Y by a triangle. Reuse the old
// center's label for one new corner, so this adds one or two vertices.
int yToDelta(Faces& faces, int center, int order, bool splitAll, std::random_device& random) {
    Boundary triangle = {center, order, splitAll ? order+1 : -1};
    std::shuffle(triangle.begin(), triangle.end(), random);
    vector<int> corner(order, -1);
    int next = 0;
    auto assignCorner = [&](int neighbor) {
        if (corner[neighbor] != -1) return;
        int& label = triangle[next++];
        if (label == -1) label = neighbor;
        corner[neighbor] = label;
    };

    for (Boundary& face : faces) {
        auto it = std::find(face.begin(), face.end(), center);
        if (it == face.end()) continue;
        size_t j = it - face.begin();
        int a = face[(j+face.size()-1)%face.size()], b = face[(j+1)%face.size()];
        assignCorner(a);
        assignCorner(b);

        // Replace a-center-b by a-corner(a)-corner(b)-b.
        it = face.erase(it);
        if (corner[b] != b) it = face.insert(it, corner[b]);
        if (corner[a] != a) face.insert(it, corner[a]);
    }
    faces.push_back(triangle);
    return splitAll ? 2 : 1;
}

// Tutte embedding. Fix the outer face on a regular polygon and solve for
// each interior vertex at the average of its neighbors.
PlanarEmbedding tutteEmbedding(const SimpleGraph& graph, const Boundary& outer) {
    int order = graph.order();
    Eigen::MatrixXd system = Eigen::MatrixXd::Zero(order, order);
    Eigen::MatrixX2d rhs = Eigen::MatrixX2d::Zero(order, 2);
    for (size_t i=0 ; i<outer.size() ; i++) {
        double angle = 2*std::acos(-1.0)*i/outer.size();
        system(outer[i], outer[i]) = 1;
        rhs.row(outer[i]) << std::cos(angle), std::sin(angle);
    }
    for (int i=0 ; i<order ; i++) {
        if (system(i, i) != 0) continue;
        system(i, i) = graph.degree(i);
        for (int j : graph.neighbors(i)) system(i, j) = -1;
    }

    Eigen::MatrixX2d xy = system.partialPivLu().solve(rhs);
    vector<array<double, 3>> points;
    for (int i=0 ; i<order ; i++) points.push_back({xy(i, 0), xy(i, 1), 0});
    return PlanarEmbedding(graph, points);
}

// The embedding orders neighbors by angle. Very small faces can lose
// precision, so verify that every original boundary still traces a face.
bool preservesFaces(const PlanarEmbedding& graph, const Faces& faces) {
    for (const Boundary& face : faces) {
        bool forward = graph.clockwiseNextFrom(face[1], face[0]) == face[2];
        for (size_t i=0 ; i<face.size() ; i++) {
            int a = face[i], b = face[(i+1)%face.size()], c = face[(i+2)%face.size()];
            if (!forward) std::swap(a, c);
            if (graph.clockwiseNextFrom(b, a) != c) return false;
        }
    }
    return true;
}

PlanarEmbedding embed(const Faces& faces, int order) {
    vector<vector<int>> adjacency(order, vector<int>(order));
    for (const Boundary& face : faces) {
        int a = face.back();
        for (int b : face) {
            adjacency[a][b] = adjacency[b][a] = 1;
            a = b;
        }
    }
    SimpleGraph graph(adjacency);

    // Prefer a triangle for CirclePacking's fixed exterior circles. If
    // rounding changes the rotation, spread the drawing over a larger rim.
    auto [small, large] = std::minmax_element(faces.begin(), faces.end(),
        [](const Boundary& a, const Boundary& b) { return a.size() < b.size(); });
    for (auto outer : {small, large}) {
        PlanarEmbedding result = tutteEmbedding(graph, *outer);
        if (preservesFaces(result, faces)) return result;
    }
    throw std::runtime_error("Insufficient precision for the planar embedding");
}

} // namespace

PlanarEmbedding randomGraph(int vertexCount) {
    if (vertexCount < 4) throw std::invalid_argument("A polyhedral graph needs at least four vertices");

    std::random_device random;
    Faces faces = {{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}};
    int order = 4;
    while (order < vertexCount) {
        vector<int> degree(order), triangles, stars;
        for (size_t i=0 ; i<faces.size() ; i++) {
            if (faces[i].size() == 3) triangles.push_back(i);
            for (int v : faces[i]) degree[v]++;
        }
        for (int v=0 ; v<order ; v++) {
            if (degree[v] == 3) stars.push_back(v);
        }

        // Euler's formula guarantees a triangular face or a cubic vertex.
        if (stars.empty() || (!triangles.empty() && std::bernoulli_distribution{}(random))) {
            deltaToY(faces, choose(triangles, random), degree, random);
            order++;
        } else {
            bool splitAll = vertexCount-order >= 2 && std::bernoulli_distribution{}(random);
            order += yToDelta(faces, choose(stars, random), order, splitAll, random);
        }
    }
    return embed(faces, order);
}
