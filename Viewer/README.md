# C++ viewer integration

See the [project README](../README.md) for build commands, controls, and website embedding. The executable includes `viewer.html.inc`, so rebuild after editing the template.

## Using the display from C++

`ObjectViewer(graph).display()` takes a `DCEL&` and shows its graph. For the
combined viewer, construct `PackingDisplay` after packing. Both classes
support `display()` and `exportHtml(path)`.

```cpp
CirclePacking packing(graph);       // Planar-GUI, graph is a DCEL
PackingDisplay view(packing);
view.exportHtml("steinitz.html");
```

The display reads vertices in DCEL order and draws one edge per twin pair.
It includes any triangulation vertices still present in the packed graph.
All flat layers use the same fixed coordinates. Dual circles use face boundary
contacts and the stored triangle inradius when available. A face with no
common contact circle is skipped if the radial error exceeds 0.1% of the radius.

The 3D view uses the inverse stereographic projection from `Circle::mapAt`.
Move the pointer over the drawing to rotate it. Both layers share the same
rotation and the original DCEL coordinates stay unchanged.

## With the newer DCEL backend

For branches organized under `src/`, place `Viewer/` beside `DCEL/` and
`CirclePacking/`, use the updated `ObjectViewer` and `PackingDisplay`
headers and implementations, and compile `Viewer/Scene.cpp`. SFML is no
longer needed. The adapter accepts the DCEL-derived `CirclePacking` and
reads radii through `getRadius`.

When the backend provides `SteinitzPolyhedron`, capture the flat view before
it overwrites the positions. Supply that same DCEL in the same vertex order
after projection so the 3D view uses the backend's actual vertices.

```cpp
CirclePacking packing(planar);      // planar is a PlanarEmbedding
packing.pack();
PackingDisplay view(packing);
SteinitzPolyhedron polyhedron(packing);
view.setPolyhedron(packing);
view.exportHtml("steinitz.html");
```
