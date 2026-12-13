#ifndef HERSCHEL_H
#define HERSCHEL_H

#include "../Graphs/Interfaces/SimpleGraph.h"
#include "../Graphs/Interfaces/PlanarEmbedding.h"

class DCEL;

void displayHerschel(DCEL& polyhedron);

inline PlanarEmbedding herschelGraph() {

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

#endif
