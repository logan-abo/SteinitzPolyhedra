# Steinitz Polyhedra

Explore a planar graph, its circle packing, and the corresponding 3D wireframe in a browser. The viewer exports a single HTML file that works offline. If you already have an export, open it directly in a browser with JavaScript enabled.

## Run the example

### Linux or WSL

Use GNU Make, a C++17 compiler, and Eigen. On Ubuntu you can install them with `sudo apt install build-essential libeigen3-dev`. From the repository root, run

```sh
make export
```

Open **`bin/steinitz.html`** in your browser. To build and launch the viewer in one step instead, run `make && ./bin/steinitz`. This writes `steinitz.html` in the current directory and asks the default browser to open it.

If Eigen is outside `/usr/include/eigen3`, use `make export EIGEN_PATH=/path/to/eigen`. Point to the directory containing `Eigen/Dense`.

### Windows with VS Code

1. Install the C/C++ extension, MinGW-w64 with GDB, and Eigen.
2. Check the compiler and Eigen paths in [tasks.json](.vscode/tasks.json) and the debugger path in [launch.json](.vscode/launch.json).
3. Press **F5** to build and run `bin/steinitz.exe`. The launch configuration writes `bin/steinitz.html` and opens it in the browser.

## Explore the drawing

Select **2D** or **3D** at the top. Each mode remembers its own checkboxes while the page is open. Clear every checkbox to hide all geometry.

| Mode | Layer | What it shows |
| --- | --- | --- |
| 2D | Circle packing | Blue circles centered on the packed vertices |
| 2D | Planar graph | Vertices and the edges connecting their centers |
| 2D | Dual packing | Orange circles through the contact points around faces |
| 3D | Circle packing | Circles mapped onto an invisible unit sphere |
| 3D | 1-skeleton | The polyhedron's vertices and edges |

**2D** starts with the graph and circle packing visible. Toggle any combination of layers to compare them at the same position and scale. Moving or clicking the pointer in the drawing leaves the graph unchanged.

**3D** starts with the circles alone. Move the pointer across the drawing to rotate horizontally and vertically without pressing a button. Enable **1-skeleton** to see the wireframe rotate with the circles. Clear **Circle packing** to inspect the wireframe alone.

The example on this branch retains the solver's triangulation vertices. Its exterior face has no common contact circle, so the dual layer shows the 11 interior circles.

## Embed a viewer on a website

Copy `bin/steinitz.html` alongside your portfolio page and add the following element. Adjust `src` if you place the file elsewhere.

```html
<iframe src="steinitz.html" title="Interactive Steinitz polyhedron"
        style="display:block;width:100%;height:clamp(400px,70vh,800px);border:0"></iframe>
```

The HTML includes the geometry, styling, and JavaScript. Visitors need no C++ installation or external libraries. To export under another filename without opening a browser, run one of these commands after building.

| Environment | Command |
| --- | --- |
| Linux or WSL | `./bin/steinitz --export my-graph.html` |
| Windows PowerShell | `.\bin\steinitz.exe --export my-graph.html` |

Each export is a snapshot. To change the example, edit the adjacency matrix and matching vertex positions in [main_test.cpp](main_test.cpp), rebuild, and replace the HTML on your site. For an existing DCEL or packing, see [the C++ integration guide](Viewer/README.md).
