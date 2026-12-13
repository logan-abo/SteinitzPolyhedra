#include "../Interfaces/ObjectViewer.h"
#include "../../Viewer/Scene.h"

namespace {

viewer::Scene capture(const DCEL& graph, bool rotating, double scale) {
    viewer::Scene scene(graph);
    if (rotating) {
        scene.project(graph);
        scene.planar.clear();
    }
    scene.scale = scale;
    return scene;
}

} // namespace

void ObjectViewer::display() const {
    capture(object, rotating, scale).display();
}

void ObjectViewer::exportHtml(const std::filesystem::path& file) const {
    capture(object, rotating, scale).exportHtml(file);
}
