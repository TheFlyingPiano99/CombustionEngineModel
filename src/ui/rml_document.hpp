#pragma once
#include "ui/primitives.hpp"
#include <memory>
#include <functional>
#include <string>

namespace SimulatorSandbox {

namespace ui {
// A procedural face participates in the RML paint order. Its bounds, type,
// caption and inherited ink come from the document and its stylesheets.
struct Instrument {
    std::string id, kind, label;
    Rectangle box;
    Color ink;
    float fontSize;
    float alignment; // left = 0, center = 0.5, right = 1
};
using Painter = std::function<void(const Instrument&)>;

// A document owns its context so multiple world-space panels can have independent pointers.
class Document {
    struct Impl;
    std::unique_ptr<Impl> impl;
public:
    explicit Document(const char* asset);
    ~Document();
    void show(const std::string& id, bool visible);
    void style(const std::string& id, const char* name, bool enabled);
    void text(const std::string& id, const std::string& value);
    void percent(const std::string& id, float fraction);
    void move(const std::string& id, Vector2 position);
    void repeat(const std::string& id, size_t count);
    void background(const std::string& id, Color color);
    void update(float width, float height, Vector2 mouse);
    std::string action() const;
    Rectangle box(const std::string& id) const;
    bool scroll(const std::string& id, float& offset);
    void render(const Painter& paint = {});
};
}

} // namespace SimulatorSandbox
