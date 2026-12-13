#include "DCEL/Interfaces/DCEL.h"

#include "Graphs/Interfaces/SimpleGraph.h"
#include "Graphs/Interfaces/PlanarEmbedding.h"

#include "Circle Packing/Interfaces/CirclePacking.h"
#include "Circle Packing/Interfaces/PackingDisplay.h"

#include <iostream>
#include <string_view>
#include <vector>
#include <array>

using std::vector;
using std::array;

int main(int argc, char** argv) {
    const bool exporting = argc == 3 && std::string_view(argv[1]) == "--export";
    if (!exporting && argc != 1) {
        std::cerr << "Usage: " << argv[0] << " [--export FILE.html]\n";
        return 1;
    }

    // SimpleGraph g({
    //     {0, 1, 1, 0},
    //     {1, 0, 1, 1},
    //     {1, 1, 0, 1},
    //     {0, 1, 1, 0}
    // });
    // vector<array<double, 3>> vertices = {
    //     {-1,  1, 0},
    //     { 1,  1, 0},
    //     {-1, -1, 0},
    //     { 1, -1, 0}
    // };

    SimpleGraph g({
        {0, 1, 1, 0, 0, 0, 0, 1},
        {1, 0, 1, 1, 0, 0, 0, 0},
        {1, 1, 0, 0, 1, 0, 1, 1},
        {0, 1, 0, 0, 1, 0, 0, 0},
        {0, 0, 1, 1, 0, 1, 0, 0},
        {0, 0, 0, 0, 1, 0, 1, 0},
        {0, 0, 1, 0, 0, 1, 0, 1},
        {1, 0, 1, 0, 0, 0, 1, 0}
    });
    vector<array<double, 3>> vertices = {
        {0.86053,0.71747,0},
        {0.94882,-0.71224,0},
        {-0.19636,-0.1477,0},
        {0.28733,-1.84507,0},
        {-0.85909,-1.46321,0},
        {-1.83687,-0.57504,0},
        {-1.34235,0.62755,0},
        {-0.27462,1.32438,0}
    };


    // Create Planar Embedding
    PlanarEmbedding planar(g, vertices);
    // Create DCEL Structure of plane graph
    DCEL embed(planar); 

    CirclePacking packingAttempt1(embed);
    PackingDisplay packingDisplay(packingAttempt1);
    try {
        if (exporting) packingDisplay.exportHtml(argv[2]);
        else packingDisplay.display();
    } catch (const std::exception& error) {
        std::cerr << "\nViewer error: " << error.what() << '\n';
        return 1;
    }
}
