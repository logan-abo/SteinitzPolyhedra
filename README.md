# Steinitz Polyhedra

## Run the example

### Linux or WSL

NEEDED: GNU Make, a C++17 compiler, and Eigen. 
`sudo apt install build-essential libeigen3-dev`

```sh
make export
```

Open **`bin/steinitz.html`** in your browser. To build and launch the viewer in one step instead, run 
`make && ./bin/steinitz`
This writes `steinitz.html` in the current directory and asks the default browser to open it.

If Eigen is outside `/usr/include/eigen3`, use 
`make export EIGEN_PATH=/path/to/eigen`
Point to the directory containing `Eigen/Dense`.

### Windows with VS Code

1. Install the C/C++ extension, MinGW-w64 with GDB, and Eigen.
2. Press **F5** to build and run `bin/steinitz.exe`. The launch configuration writes `bin/steinitz.html` and opens it in the browser.

## Export the drawing
Linux: 
        `./bin/steinitz --export my-graph.html`
Widnows: 
        `.\bin\steinitz.exe --export my-graph.html` |