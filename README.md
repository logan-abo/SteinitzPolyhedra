# Steinitz Polyhedra

## Run the test graph (Herschel enneahedron)

### Linux or WSL

**NEEDED** GNU Make, a C++17 compiler, and Eigen.
`sudo apt install build-essential libeigen3-dev`

```sh
make test
make export
```

Run `make herschel` or `make && ./bin/steinitz`
This writes `out/steinitz.html`

If Eigen is outside `/usr/include/eigen3`, use
`make export EIGEN_PATH=/path/to/eigen`.
Point to the directory containing `Eigen/Dense`.

### Windows with VS Code

Install the C/C++ extension, MinGW-w64 with GDB, and Eigen.

## Random polyhedral graphs

Run `make random` to generate and display a fresh 10-vertex graph. To save
the viewer without opening a browser, run `make bin/random` followed by
`./bin/random --export random.html`. The file is written to `out/random.html`.

```cpp
#include "Graphs/Interfaces/RandomGraph.h"

PlanarEmbedding graph = randomGraph(12);
```

`randomGraph(n)` starts with the tetrahedron and grows to exactly `n` vertices
(`n >= 4`). It reverses the [simplified Y–Δ and Δ–Y reductions](https://www.cambridge.org/core/journals/proceedings-of-the-royal-society-of-edinburgh-section-a-mathematics/article/tropical-graph-curves/38D90E4E5EBD6CAB73F68DA8B155EF49)
described in section 5.

- On a triangular face, add a Y and keep enough rim edges for every corner
  to retain degree at least three.
- At a degree-three vertex, subdivide two or three spokes and replace the
  Y with a triangle. This adds one or two vertices.

The generator uses `std::random_device` directly and computes a Tutte embedding
with a face of maximum edge count on the exterior. A triangle is exterior
only when every face is triangular. Some graphs are more likely than others.

`make test` runs both Herschel and the random graph test. Run
`./bin/random --headless` to repeat just the random checks.

## Export the drawing

- Linux `./bin/steinitz --export my-graph.html`
- Windows `.\bin\steinitz.exe --export my-graph.html`

`ObjectViewer(graph).display()` takes a `DCEL&` and shows its graph. For the combined viewer, construct `PackingDisplay` after packing. Both classes support `display()` and `exportHtml(path)`.

## Demo

```cpp
CirclePacking packing(planar);      // planar is a PlanarEmbedding
packing.pack();
PackingDisplay view(packing);
SteinitzPolyhedron polyhedron(packing);
view.setPolyhedron(packing);
view.exportHtml("steinitz.html");
```

## References

- Gerald L. Orick, Kenneth Stephenson and Charles Collins (2017).
  [A linearized circle packing algorithm](https://doi.org/10.1016/j.comgeo.2017.03.002).
  This is the project's starting point. [CirclePacking.cpp](src/CirclePacking/Implementations/CirclePacking.cpp) follows 3.1

- Günter M. Ziegler (2004).
  [Convex Polytopes: Extremal Constructions and f-Vector Shapes](https://math.duke.edu/~ezra/PCMI2004/ziegler.jcp.pdf#page=12).
  Section 1.3 explains the circle-packing proof of Steinitz's theorem.

- Alexander I. Bobenko and Boris A. Springborn (2004).
  [Variational principles for circle patterns and Koebe's theorem](https://arxiv.org/abs/math/0203250).
  This supplies the theory of prescribed intersection angles

- Boris A. Springborn (2005).
  [A unique representation of polyhedral types](https://arxiv.org/abs/math/0401005).
  Theorem 2 gives the canonical realization.

- Jason Cantarella and Henrik Schumacher (2022).
  [Computing the Conformal Barycenter](https://arxiv.org/abs/2004.03958).
  The hyperbolic gradient and Hessian give the Newton direction used in `springbornTransform()` to center the contacts.

- D. E. Muller and F. P. Preparata (1978).
  [Finding the intersection of two convex polyhedra](https://doi.org/10.1016/0304-3975(78)90051-8).
  Their doubly connected edge list is the historical basis for the [DCEL](src/DCEL/Implementations/DCEL.cpp). The project uses twin half-edges and next pointers to traverse vertex neighborhoods and face boundaries.
