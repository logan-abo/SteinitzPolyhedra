#ifndef RANDOMGRAPH_H
#define RANDOMGRAPH_H

#include "PlanarEmbedding.h"

// Grow a simple 3-connected plane graph from K4. Requires at least four vertices.
PlanarEmbedding randomGraph(int vertexCount);

#endif
