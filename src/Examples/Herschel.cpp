#include "Herschel.h"
#include "../DCEL/Interfaces/DCEL.h"
#include "../DCEL/Interfaces/ObjectViewer.h"
#include "../DCEL/Interfaces/Vertex.h"

#include <Eigen/Dense>
#include <algorithm>

using Eigen::Vector3d;

void displayHerschel(DCEL& polyhedron) {
    // Align the two mirror planes with the screen axes. The pairs F,H
    // and C,I are exchanged by the respective reflections.
    auto point = [&](int i) { return Vector3d(polyhedron.vertices[i]->position.data()); };
    Vector3d x = (point(5) - point(7)).normalized();
    Vector3d z = x.cross(point(2) - point(8)).normalized();
    Vector3d y = z.cross(x);

    double radius = 0;
    for (Vertex* vertex : polyhedron.vertices) {
        Vector3d p(vertex->position.data());
        radius = std::max(radius, p.norm());
        vertex->relocate({x.dot(p), y.dot(p), z.dot(p)});
    }

    ObjectViewer viewer(polyhedron);
    viewer.setScale(370/radius);
    viewer.rotating = true;
    viewer.display();
}
