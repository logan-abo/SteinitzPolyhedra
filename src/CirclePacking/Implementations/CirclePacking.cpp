#define _USE_MATH_DEFINES

#include "../../Graphs/Interfaces/PlanarEmbedding.h"
#include "../Interfaces/CirclePacking.h"
#include "../Interfaces/CircleVertex.h"
#include "../Interfaces/ConductanceEdge.h"
#include "../../DCEL/Interfaces/Vertex.h"
#include "../../DCEL/Interfaces/HalfEdge.h"
#include "../../DCEL/Interfaces/Face.h"
#include "../../DCEL/Interfaces/DCEL.h"

#include <Eigen/Dense>

#include <cmath>
#include <vector>
#include <unordered_map>
#include <array>
#include <unordered_set>
#include <numeric>
#include <algorithm>
#include <iostream>
#include <chrono>
#include <stdexcept>

using std::vector;
using std::unordered_map;
using std::array;
using std::sqrt;
using std::pow;

namespace {
    double boundaryAngle(double a, double b, double rho) {
        double sineSquared = a*b / ((rho-a)*(rho-b));
        return 2*std::asin(sqrt(std::clamp(sineSquared, 0.0, 1.0)));
    }
}


// These could eventually be replaced with templating
CircleVertex* CirclePacking::cast(Vertex* vertex) const {
    return static_cast<CircleVertex*>(vertex);
}

ConductanceEdge* CirclePacking::cast(HalfEdge* edge) const {
    return static_cast<ConductanceEdge*>(edge);
}


Vertex* CirclePacking::allocateVertex(array<double, 3> coords) {

    return new CircleVertex(coords, 0.5);
}

HalfEdge* CirclePacking::allocateHalfEdge(Vertex* vertex) {

    return new ConductanceEdge(vertex);
}


CirclePacking::CirclePacking(const PlanarEmbedding& planeGraph) {

    // Effectively call the parent DCEL constructor. This is necessary
    // to call the specific factory methods which will not work in the DCEL
    // default constructor. 
    buildFromEmbedding(planeGraph);

    // pack();
    
}

//THE ALGORITHM
//STEP A: Place the Exterior Circles
//  Estimate solution to MONOTONIC angle sum condition (start above zero, increase)
//      place first exterior vertex circle on x-axis
//      use estimated external radius to calculate location of next exterior circle
//      place all exterior circles succeessively
//  Rescale all circles to be within unit circle 
//
//STEP B: Place the Interior Circles
//  Calculate radius of incircles for each face
//  Calculate edge conductance using inradii
//  Calculate node conductance (sum of incident edge conductance)
//  Create Transition probability matrix
//  Solve matrix system for centers of interior vertices
//
//STEP C: Resize Circle Sizes Based on New Placements
//  Calculate angles of sectors for every vertex
//      Calculate aim ofevery vertex (2PI if interior, sum of sector angles if exterior)
//      Use this to calculate effective radius of every vertex
void CirclePacking::pack() {

    vector<Vertex*> originalOrder = vertices;
    for (Vertex* vertex : vertices) vertex->position[2] = 0;

    // Packing algorithm requires a somewhat (ignore exterior face) maximal planar graph
    vector<Vertex*> addedVertices = triangulate();

    // The step involving solving the linear system relies on the vertices being in order:
    // Interior vertices first (any order) then exterior vertices, added counterclockwise
    sortVertices();

    std::cout << "Starting Packing..." << std::endl;
    std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();

    // With three boundary circles we can fix the symmetric placement once
    // (Orick, Stephenson and Collins, section 3.2).
    if (exteriorVertices.size() == 3) {
        for (Vertex* vertex : exteriorVertices) setRadius(vertex, 0.5);
        placeExteriorCircles();
    }

    // Check geometric tangency, including the closing edge of the boundary.
    bool tangent = false;
    for (int i=0 ; i<500 ; i++) {

        if (exteriorVertices.size() != 3) placeExteriorCircles();
        placeInteriorCircles();
        computeEffectiveRadii();

        tangent = std::all_of(edges.begin(), edges.end(), [this](HalfEdge* edge) {
            double sum = getRadius(edge->origin) + getRadius(edge->twin->origin);
            return sum > 0 && std::abs(edge->length() - sum) <= 1e-11 * sum;
        });
        if (tangent) break;
    }

    std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
    std::cout << "Total Elapsed time: ";
    std::cout << std::chrono::duration_cast<std::chrono::milliseconds>(end - begin).count()/1000.0;
    std::cout << " seconds" << std::endl;

    // Undo the fans and the temporary ordering used by the linear system.
    for (auto it=addedVertices.rbegin() ; it!=addedVertices.rend() ; ++it) {
        deleteVertex(*it);
    }
    vertices.swap(originalOrder);
    if (!tangent) {
        throw std::runtime_error("Circle packing did not converge in 500 iterations");
    }
}


// Circle Packing alogirthm requires that the exterior vertices are last
// and in counter-clockwise order.
// Exterior Vertices should be sorted counter clockwise but otherwise the:
// updateExterior()/setExterior() method will handle this.
void CirclePacking::sortVertices() {

    vector<Vertex*> interiorVertices;

    // Find interior  vertices
    for (Vertex* vertex : vertices) {

        if (!exteriorVertices.count(vertex)) {
            interiorVertices.push_back(vertex);
        }
    }

    vertices.clear();
    interiorVertexCount = interiorVertices.size();

    for (Vertex* vertex : interiorVertices) {
        vertices.push_back(vertex);
    }
    for (Vertex* vertex : exteriorFace->vertices()) {
        vertices.push_back(vertex);
    }

}


//STEP C:
//  Calculate angles of sectors for every vertex
//      Calculate aim ofevery vertex (2PI if interior, sum of sector angles if exterior)
//      Use this to calculate effective radius of every vertex
//
void CirclePacking::computeEffectiveRadii() {

    //Effective radii for interior vertices
    // Aim is 2pi
    // same number of sectors as degree
    for (int i=0 ; i<interiorVertexCount ; i++) {

        HalfEdge* start = vertices[i]->leaving;
        HalfEdge* current = start;

        double areaSum = 0;

        do {

            double angle = current->angleWith(current->twin->next);

            //Sector radius calculation depends on face, 
            //Current edge is exterior to the sector angle we just calculated so:
            //  next edge (counterclockwise along the vertex) must be used
            double radius = sectorRadius(current->twin->next);

            areaSum += angle*radius*radius;

            current = current->twin->next;
        }
        while (current != start);

        setRadius(vertices[i], sqrt(areaSum / (2*M_PI)));

    }

    if (exteriorVertices.size() == 3) return;

    //Effective radii for exterior vertices:
    //  Aim has to be calculated
    //  there is degree-1 sectors
    for (size_t i=interiorVertexCount ; i<vertices.size() ; i++) {

        double areaSum = 0;
        double aim = 0;

        HalfEdge* current = vertices[i]->leaving;

        int deg = degree(vertices[i]);
        for (int j=0 ; j<deg-1 ; j++) {

            double angle = current->angleWith(current->twin->next);
            double radius = sectorRadius(current->twin->next);

            areaSum += angle*radius*radius;

            aim += angle;

            current = current->twin->next;

        }

        setRadius(vertices[i], sqrt(areaSum / aim));
    }

}
//
double CirclePacking::sectorRadius(HalfEdge* edge) const {

    // much nicer than index-modulo, takes advantage of DCEL pointers
    return ( edge->length() - edge->next->length() + edge->next->next->length() ) / 2;

}


//STEP A:
//  Estimate solution to MONOTONIC angle sum condition
//      place first exterior vertex circle on x-axis
//      use estimated external radius to calculate location of next exterior circle
//      place all exterior circles succeessively
//  Rescale all circles to be within unit circle 
//
// Using the radius of the bounding circle, the exterior circles can be placed 1 by 1
void CirclePacking::placeExteriorCircles() {

    double rho = estimateBoundingRadius();

    //Place the first exterior circle
    vertices[interiorVertexCount]->relocate({
        rho - getRadius(vertices[interiorVertexCount]),
        0,
        vertices[interiorVertexCount]->position[2]
    });

    double cummulativeAngle = 0;

    for (size_t i=interiorVertexCount+1 ; i<vertices.size() ; i++) {

        double radius = rho - getRadius(vertices[i]);
        cummulativeAngle += boundaryAngle(getRadius(vertices[i-1]), getRadius(vertices[i]), rho);

        vertices[i]->relocate({
            radius*std::cos(cummulativeAngle),
            radius*std::sin(cummulativeAngle),
            vertices[i]->position[2]
        });
    }

    scaleToUnitDisc(rho);

}
//
// This is the radius of the circle which bounds the entire packing.
// All vertices of the exterior face are internally tangent to this circle.
// The function for the radius is monotic so a simple estimating technique suffices.
double CirclePacking::estimateBoundingRadius() const { 

    double upper = std::accumulate(vertices.begin()+interiorVertexCount, vertices.end(), 0.0,
        [this](double s, Vertex* v) {
            return s + getRadius(v);
        });
    // Each adjacent pair must fit across the diameter. Smaller trial
    // radii give undefined angles, and coarse bisection leaves a visible seam.
    double lower = 0;
    for (HalfEdge* edge : exteriorFace->edges()) {
        lower = std::max(lower, getRadius(edge->origin) + getRadius(edge->twin->origin));
    }

    for (int i=0 ; i<55 ; i++) {
        double rho = (upper+lower)/2;
        if (rho == lower || rho == upper) break;
        if (sumExteriorOverRho(rho) < 2*M_PI) upper = rho;
        else lower = rho;
    }
    return (upper+lower)/2;
}
//
double CirclePacking::sumExteriorOverRho(double rho) const {

    double sum = 0;

    double previous = getRadius(vertices.back());
    for (size_t i=interiorVertexCount ; i<vertices.size() ; i++) {
        double radius = getRadius(vertices[i]);
        sum += boundaryAngle(previous, radius, rho);
        previous = radius;
    }
    return sum;
}
//
// This scales the entire circle to be packed in the unit disc.
// Not a necessary step but it keeps the packing a consistent size.
void CirclePacking::scaleToUnitDisc(double boundingRadius) {

    for (Vertex* vertex : vertices) {

        vertex->scale(1/boundingRadius);

    }

}


//STEP B: the magic
//  Calculate radius of incircles for each face
//  Calculate edge conductance using inradii
//  Calculate node conductance (sum of incident edge conductance)
//  Create Transition probability matrix
//The crucial step: solve matrix system for centers of interior vertices
//
// Only deals with effective radius to compute an inradius of the given circle triples
void CirclePacking::computeInradii() {

    for (Face* face : faces) {
        if (! face->isExterior) {

            double ra = getRadius(face->edge->origin);
            double rb = getRadius(face->edge->next->origin);
            double rc = getRadius(face->edge->next->next->origin);

            face->inradius = sqrt( (ra*rb*rc) / (ra+rb+rc) );

        }
    }
}
//
// Edge conductance is zero for exterior edges
void CirclePacking::computeEdgeConductance() {

    for (HalfEdge* edge : edges) {

        double conductance = (edge->face->inradius + edge->twin->face->inradius) /
                             (getRadius(edge->origin) + getRadius(edge->twin->origin));

        cast(edge)->conductance = conductance;

    }
}
//
// Compute all the edge conductance together. Necessary to normalize for Markov Probabilities
Eigen::MatrixXd CirclePacking::transitionProbabilities() const {

    // Vertex Lookup for creating matrices
    // This shouldn't get recreated every time, it does not change.
    // See comment in header file for why it exists 
    unordered_map<Vertex*, int> lookup;
    for (size_t i=0 ; i<vertices.size() ; i++) {

        lookup[vertices[i]] = i;
    }

    Eigen::MatrixXd transitionProbabilities = Eigen::MatrixXd::Zero(vertices.size(), vertices.size());

    // Load the edge conductances into the matrix
    for (size_t i=0 ; i<edges.size() ; i++) {

        ConductanceEdge* edge = cast(edges[i]);
        transitionProbabilities(lookup[edge->origin], lookup[edge->twin->origin]) = edge->conductance;
    }

    // Divide every element by the corresponding row sums to get Markov probabilities
    transitionProbabilities.array().colwise() /= transitionProbabilities.rowwise().sum().array();

    return transitionProbabilities;
}
//
void CirclePacking::placeInteriorCircles() {

    computeInradii();
    computeEdgeConductance();

    Eigen::MatrixXd transitions = transitionProbabilities();

    // Transition probabilities within interior vertices
    Eigen::MatrixXd A0 = transitions.block(0, 0, interiorVertexCount, interiorVertexCount);
    // Subtract the identity
    Eigen::MatrixXd B0 = A0 - Eigen::MatrixXd::Identity(interiorVertexCount, interiorVertexCount);

    // Transition probabilities between interior and exterior vertices
    Eigen::MatrixXd Ad = transitions.block(0, interiorVertexCount, interiorVertexCount, vertices.size()-interiorVertexCount);

    // Positions of exterior vertices
    Eigen::MatrixXd Zd = Eigen::MatrixXd::Zero(vertices.size()-interiorVertexCount, 2);
    for (size_t i=interiorVertexCount ;  i<vertices.size() ; i++) {

        Zd(i-interiorVertexCount, 0) = vertices[i]->position[0];
        Zd(i-interiorVertexCount, 1) = vertices[i]->position[1];

    }

    // Sparse matrix solving algorithm
    Eigen::MatrixXd Z0 = B0.lu().solve(-Ad * Zd);

    //update innerCenter->position based on result
    for (int i=0 ; i<interiorVertexCount ; i++) {
        vertices[i]->position[0] = Z0(i, 0);
        vertices[i]->position[1] = Z0(i, 1);
    }
}


void CirclePacking::setRadius(Vertex* vertex, double rad) {

    cast(vertex)->radius = rad;
}

double CirclePacking::getRadius(Vertex* vertex) const {

    return cast(vertex)->radius;
}

array<double, 3> CirclePacking::tangencyPoint(HalfEdge* edge) {
    Vertex* a = edge->origin;
    Vertex* b = edge->twin->origin;
    double t = getRadius(a) / (getRadius(a) + getRadius(b));
    return {a->position[0] + t*(b->position[0] - a->position[0]),
            a->position[1] + t*(b->position[1] - a->position[1]), 0};
}



//Original Visualizer for multi-circles around vertex (uncut sectors)
// void CirclePacking::createInitialSectors() {
// 
//     for (Face* face : object->faces) {
//         if (! face->isExterior) {
// 
//             auto vertices = face->vertices();
//             auto faceEdges = face->edges();
// 
//             array<double, 3> lengths;
// 
//             for (int i=0 ; i<faceEdges.size() ; i++) {
//                 lengths[i] = faceEdges[i]->length();
//             }
//             for (int i=0 ; i<vertices.size() ; i++) {
// 
//                 double radius = (lengths[i] + lengths[(i+2)%3] - lengths[(i+1)%3]) / 2;
// 
//                 Circle* circle = new Circle({vertices[i]->position[0], 
//                                              vertices[i]->position[1]}, 
//                                             radius);
//                 circles.push_back(circle);
// 
//             }
// 
//         }
//     }
// 
// }
