#pragma once

#include "../../Viewer/Scene.h"

class CirclePacking;

class PackingDisplay {
public:
    // Capture the flat packing before SteinitzPolyhedron relocates its vertices.
    explicit PackingDisplay(CirclePacking& obj);
    void setPolyhedron(const DCEL& projected) { scene.project(projected); }

    void display() const { scene.display(); }
    void exportHtml(const std::filesystem::path& file) const { scene.exportHtml(file); }

private:
    viewer::Scene scene;
};
