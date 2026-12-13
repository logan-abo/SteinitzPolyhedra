#include "../Interfaces/PackingDisplay.h"
#include "../Interfaces/CirclePacking.h"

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
    scene.dual = packing.dualCircles();
}
