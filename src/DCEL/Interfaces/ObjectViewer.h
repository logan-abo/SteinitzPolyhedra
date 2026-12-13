#pragma once

#include <filesystem>

class DCEL;

class ObjectViewer {
public:
    explicit ObjectViewer(DCEL& obj) : object(obj) {}

    void display() const;
    void exportHtml(const std::filesystem::path& file) const;

    // Also accept the projected DCEL used by the polyhedron branch.
    bool rotating = false;
    void setScale(double newScale) { scale = newScale; }

private:
    DCEL& object;
    double scale = 0;
};
