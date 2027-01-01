#pragma once
#include "ui/rml_document.hpp"
#include <array>

namespace SimulatorSandbox {

namespace ui {
struct ChromeState {
    bool menu, paused, workshop, visible, freeCamera, profiling, history, undo, redo, bay;
    bool spawn, boat, incomplete;
    size_t loaded, total;
    std::array<bool, 7> open;
    std::array<bool, 5> selected;
};

class Chrome {
    Document view{"chrome.rml"};
public:
    static constexpr std::array settings{"camera", "smoke", "avatar", "obstacle", "audio", "atmosphere", "world"};
    static constexpr std::array stations{"engine", "console", "desk", "radio", "board"};

    void update(const ChromeState& s, float width, float height, Vector2 mouse) {
        view.show("capture", s.profiling && !s.menu && !s.freeCamera);
        view.show("menu", s.menu);
        view.show("tools", !s.menu);
        if (s.menu) {
            view.style("menu", "paused", s.paused);
            view.show("subtitle", s.workshop);
            view.show("loading", s.total > 0);
            if (s.total) {
                view.text("tiles", std::to_string(s.loaded)+" / "+std::to_string(s.total));
                view.percent("progress", float(s.loaded)/s.total);
            }
        } else {
            view.show("left", s.visible);
            view.show("settings", !s.freeCamera);
            view.show("stations", s.visible && !s.freeCamera);
            view.show("console", !s.profiling);
            view.show("desk", !s.profiling);
            view.show("testing", s.profiling);
            view.show("hide", s.visible);
            view.show("show", !s.visible);
            view.show("history", s.visible && s.history);
            view.style("undo", "disabled", !s.undo);
            view.style("redo", "disabled", !s.redo);
            view.show("incomplete", s.visible && !s.freeCamera && s.incomplete);
            view.show("bay", s.visible && s.bay);
            view.show("spawn", s.freeCamera && s.spawn);
            view.text("vehicle", s.boat ? "BOAT" : "TRUCK");
            for (size_t i = 0; i < settings.size(); ++i) view.style(settings[i], "selected", s.open[i]);
            for (size_t i = 0; i < stations.size(); ++i) view.style(stations[i], "selected", s.selected[i]);
        }
        view.update(width, height, mouse);
    }
    void progress(const std::string& phase, const std::string& setting, float fraction) {
        view.text("phase", phase);
        view.text("setting", setting);
        view.percent("completed", fraction);
    }
    std::string action() const { return view.action(); }
    void render() { view.render(); }
};
}

} // namespace SimulatorSandbox
