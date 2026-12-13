# Steinitz Polyhedra

## Run the test graph (Herschel enneahedron)

### Linux or WSL

**NEEDED** GNU Make, a C++17 compiler, and Eigen.
`sudo apt install build-essential libeigen3-dev`

```sh
make test
make export
```

Open **`out/steinitz.html`** in your browser. To build and launch the viewer in one step instead, run
`make herschel` or `make && ./bin/steinitz`.
This writes `out/steinitz.html` in the current directory and asks the default browser to open it.

If Eigen is outside `/usr/include/eigen3`, use
`make export EIGEN_PATH=/path/to/eigen`.
Point to the directory containing `Eigen/Dense`.

### Windows with VS Code

Install the C/C++ extension, MinGW-w64 with GDB, and Eigen.

## Export the drawing

- Linux `./bin/steinitz --export my-graph.html`
- Windows `.\bin\steinitz.exe --export my-graph.html`

## C++ viewer integration

The executable includes `viewer.html.inc`, so rebuild after editing the template.

`ObjectViewer(graph).display()` takes a `DCEL&` and shows its graph. For the
combined viewer, construct `PackingDisplay` after packing. Both classes
support `display()` and `exportHtml(path)`.

Capture the flat view before `SteinitzPolyhedron` overwrites the positions.
Supply that same DCEL in the same vertex order after projection so the 3D
view uses the backend's actual vertices.

```cpp
CirclePacking packing(planar);      // planar is a PlanarEmbedding
packing.pack();
PackingDisplay view(packing);
SteinitzPolyhedron polyhedron(packing);
view.setPolyhedron(packing);
view.exportHtml("steinitz.html");
```

The display reads vertices in DCEL order and draws one edge per twin pair.
It includes any triangulation vertices still present in the packed graph.
All flat layers use the same fixed coordinates. Dual circles use face boundary
contacts and the stored triangle inradius when available. A face with no
common contact circle is skipped if the radial error exceeds 0.1% of the radius.

Move the pointer over the drawing to rotate it. Both layers share the same
rotation and the original DCEL coordinates stay unchanged.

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
