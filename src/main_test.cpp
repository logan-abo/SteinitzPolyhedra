#include "Examples/Herschel.h"
#include "CirclePacking/Interfaces/CirclePacking.h"
#include "CirclePacking/Interfaces/SteinitzPolyhedron.h"

int main() {
    PlanarEmbedding planar = herschelGraph();
    CirclePacking packing(planar);
    packing.pack();

    SteinitzPolyhedron polyhedron(packing);
    displayHerschel(packing);
}
