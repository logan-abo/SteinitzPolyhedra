#ifndef STEINITZPOLYHEDRON_H
#define STEINITZPOLYHEDRON_H

class CirclePacking;

class SteinitzPolyhedron {

    public:

        // Replace the planar centers with the Springborn realization in place.
        explicit SteinitzPolyhedron(CirclePacking& packing);

};

#endif
