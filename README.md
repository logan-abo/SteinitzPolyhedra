# Steinitz polyhedra

The input is a straight-line planar embedding of a simple, 3-connected graph. The
packing and the polyhedron use the same DCEL. Both executables display only
the Springborn realization. Its edges touch the unit sphere, and the centroid
of the edge contacts is the origin.

## Run the Herschel enneahedron

Build with C++17, GNU Make, Eigen and SFML 2.6 under Linux or WSL. The Makefile
looks for Eigen in `/mnt/c/eigen-5.0.0` and `/usr/include/eigen3`. Set
`EIGEN_PATH` to use another installation.

| Command | Result |
| --- | --- |
| `make herschel` | Check the Herschel graph and display the rotating polyhedron. |
| `make test` | Run the same geometry checks with each of the nine exterior faces, without opening a window. |
| `make && ./bin/steinitz_solver` | Display the rotating Springborn realization directly. |

Press **Home** to pause with the two Herschel mirror planes aligned to the
screen axes. **Space** pauses or resumes rotation at the current angle.

The [Herschel test](tests/herschel.cpp) checks the original DCEL, planar contacts,
both reflections, tangency on the open edge segments and all nine supporting
planes. It independently recovers the 18 contacts from the final 3D segments
and checks that the norm of their mean is below $10^{-9}$.

## Constructing the Springborn realization

`CirclePacking::pack()` uses the linearized algorithm of
[Orick, Stephenson and Collins](https://doi.org/10.1016/j.comgeo.2017.03.002).
It adds temporary fans to bounded polygonal faces, solves the disk packing, then
removes the fans. This supplies the starting circles for `SteinitzPolyhedron`.

The vertex circles of each polygonal face must share an orthogonal face circle
for the corresponding cone apices to be coplanar. Möbius maps
preserve orthogonality, so they cannot repair a missing face circle. A fan
alone only requires its center circle to be tangent to its neighbors.

The construction follows the orthogonal circle pattern in
[Ziegler, section 1.3](https://math.duke.edu/~ezra/PCMI2004/ziegler.jcp.pdf#page=12).
A local Newton solve refines the planar vertex circles $(c_i,r_i)$ together
with one auxiliary circle $(d_f,R_f)$ per face, including the exterior.

* For every edge $ij$, $\|c_i-c_j\|=r_i+r_j$.
* For every incidence $i\in f$, $\|c_i-d_f\|^2=r_i^2+R_f^2$.

[Springborn's Theorem 2](https://arxiv.org/abs/math/0401005) specifies a
unique shape up to rotations and reflections. For each undirected edge $ij$,
the refined circles give a planar contact
$q_{ij}=(r_j c_i+r_i c_j)/(r_i+r_j)$. Each edge contributes once.

The solver chooses an offset $p$ and positive scale $s$ for the Möbius map
$z\mapsto(z-p)/s$. With $u=(q_{ij}-p)/s$, the spherical contact is

$$
t_{ij}=\frac{(2u_x,2u_y,\|u\|^2-1)}{1+\|u\|^2}.
$$

The goal is $\sum_{ij}t_{ij}=0$. The solver uses a bounded hyperbolic Newton
step in the upper half-space $(p,s)$. In an orthonormal frame the negative
gradient is $\sum t_{ij}$ and the Hessian is $\sum(I-t_{ij}t_{ij}^T)$.
The solver stops when the contact mean has norm below $10^{-13}$. See
[Cantarella and Schumacher](https://arxiv.org/abs/2004.03958) for the
conformal barycenter method.

For a normalized vertex circle $(c,r)$ put $P=\|c\|^2-r^2$. Its cone apex is

$$
a=\frac{(2c_x,2c_y,P-1)}{1+P}.
$$

The code requires $1+P>0$ so the apex remains finite on the correct side
of the circle. At a contact point on the sphere
the two adjacent apices lie in opposite directions along the same tangent line.
For a normalized face circle $(d,R)$ put $Q=\|d\|^2-R^2$. Substitution gives

$$
(2d_x,2d_y,Q-1)\cdot a-(1+Q)
= -\frac{2(\|c-d\|^2-r^2-R^2)}{1+P}.
$$

The right side vanishes at incident vertices. The code checks its strict sign
at every other vertex, with the orientation reversed for the exterior face.
This verifies that each plane supports the solid.

The solvers use floating-point arithmetic and can report nonconvergence.
The refinement uses temporary Eigen matrices and adds no DCEL elements.
On success the constructor replaces the DCEL positions with 3D apices in place.

## References

The local `ref/` directory is ignored by Git. The PDFs include the sources
linked above and two further references on
[orthogonal circle patterns](https://arxiv.org/abs/math/0203250) and
[centering Koebe polyhedra](https://arxiv.org/abs/1804.07572).
