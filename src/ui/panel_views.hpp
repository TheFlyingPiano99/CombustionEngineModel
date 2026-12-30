#pragma once
#include "ui/rml_document.hpp"
#include <array>
#include <cmath>
#include <functional>
#include <vector>

struct EngineControlInput;
namespace view_settings { struct Settings; }

namespace ui {
    struct Surface {
        float width, height;
        Vector2 mouse;
    };

    struct DialogControl {
        // A readout only shows its text: amber when its value is not 0, dim below 0.
        enum class Kind { slider, toggle, button, cycle, readout };
        Kind kind;
        const char* label;
        std::string text;                              // value, lamp state, button caption or the cycled choice
        float value = 0;                               // the slider's; a toggle is on when not 0
        float minimum = 0;
        float maximum = 1;
        // A slider's new value, a cycle's step (+1 / -1); toggles and buttons ignore it.
        std::function<void(view_settings::Settings&, EngineControlInput&, float)> set;
        float wheelStep = 0; // zero uses the default 2% of the slider range
    };

    using DialogKind = DialogControl::Kind;
    // ---- Layout, shared by drawing and mouse input ----

    struct Layout {
        Rectangle gaugePlate;
        Vector2 slowCrankLamp;
        Vector2 superchargerLamp;
        Vector2 superchargerGearLamp;
        Vector2 superchargerSlipLamp;
        std::array<Rectangle, 3> leverSlots;   // throttle, mixture, coolant
        std::vector<Vector2> magnetoSwitches;
        Vector2 starterButton;
        Vector2 pauseLamp;
        Rectangle gearWindow;                  // propeller gear ratio readout in the tachometer plate corner
        Rectangle fuelGauge;                   // fuel reserve sight glass in the opposite corner
        Vector2 lowFuelLamp;
        Vector2 overspeedLamp;                 // below the LOW FUEL lamp
        Rectangle nameplate;                   // engine name plate with the engine selector arrows
        Rectangle previousEngineButton;
        Rectangle nextEngineButton;
        Rectangle pitchPlate, governorSwitch;
        std::array<Rectangle, 4> pushButtons;   // RPM -/+, pitch -/+
    };

    // RmlUi accumulates fractional cell widths as it lays out a flex row.
    // Reconstruct exact equal divisions for the original dial meshes. Preserve
    // custom offsets or widths that are outside floating-point rounding error.
    struct DialBounds { Vector2 center; float radius; };
    inline DialBounds dialBounds(Rectangle plate, Rectangle cell) {
        const auto axis = [](float origin, float span, float start, float size) {
            const float count = size > 0 ? std::round(span / size) : 0;
            if (count > 0) {
                const float exact = span / count;
                const float index = std::round((start - origin) / exact);
                if (std::abs(size - exact) < .001f && std::abs(start - (origin + index * exact)) < .001f)
                    return std::pair{origin + exact * (index + .5f), exact};
            }
            return std::pair{start + size / 2, size};
        };
        auto [x, w] = axis(plate.x, plate.width, cell.x, cell.width);
        auto [y, h] = axis(plate.y, plate.height, cell.y, cell.height);
        return {{x, y - 14}, std::min(w / 2 - 16, h / 2 - 30)};
    }

#ifndef ENGINE_VULKAN_VIEW
    // The standalone window can have arbitrary proportions. Retain the grid
    // that maximizes dial radius, including the space for the engraved titles.
    inline void fitGauges(Document& document, Rectangle plate, bool boosted) {
        constexpr std::array ids{"manifold", "power", "flow", "ratio", "exhaust", "cylinder",
                                 "oil", "coolant", "interstage", "impeller"};
        const int count = boosted ? 10 : 8;
        const auto radius = [&](int columns) {
            const int rows = (count + columns - 1) / columns;
            return std::min(plate.width / columns / 2 - 16, plate.height / rows / 2 - 30);
        };
        int columns = 1;
        for (int i = 2; i <= count; ++i)
            if (radius(i) > radius(columns)) columns = i;
        document.style("gauges", "adaptive", true);
        for (int i = 0; i < count; ++i) document.percent(ids[i], 1.f / columns);
    }
#endif

    inline Layout computeLayout(Surface surface, std::shared_ptr<Document>& document, std::size_t magnetoCount, bool cooling, bool desk) {
        if (!document) document = std::make_shared<Document>("dashboard.rml");
        auto& view = *document;
        // The standalone dashboard combines engine selection and instruments.
#ifdef ENGINE_VULKAN_VIEW
        const bool instruments = !desk;
#else
        const bool instruments = true;
#endif
        view.show("instruments", instruments);
        view.show("previous", desk);
        view.show("next", desk);
        view.repeat("magneto", magnetoCount);
        const size_t leverCount = cooling ? 3 : 2;
        view.repeat("lever", leverCount);
        view.update(surface.width, surface.height, surface.mouse);

        Layout layout{};
        layout.nameplate = view.box("nameplate");
        layout.previousEngineButton = view.box("previous");
        layout.nextEngineButton = view.box("next");
        if (!instruments) return layout;

        const auto origin = [&](const char* id) {
            const auto box = view.box(id);
            return Vector2{box.x, box.y};
        };
        layout.gaugePlate = view.box("gauges");
        layout.slowCrankLamp = origin("slow");
        layout.superchargerLamp = origin("blower");
        layout.superchargerGearLamp = origin("gearLamp");
        layout.superchargerSlipLamp = origin("slip");
        for (size_t i = 0; i < leverCount; ++i)
            layout.leverSlots[i] = view.box("slot"+std::to_string(i));
        for (size_t i = 0; i < magnetoCount; ++i) {
            const auto cell = view.box("magneto"+std::to_string(i));
            layout.magnetoSwitches.push_back({cell.x + cell.width/2, cell.y + cell.height/2});
        }
        layout.starterButton = origin("starter");
        layout.pauseLamp = origin("pause");
        layout.gearWindow = view.box("gear");
        layout.fuelGauge = view.box("fuel");
        layout.lowFuelLamp = origin("low");
        layout.overspeedLamp = origin("overspeed");
        layout.pitchPlate = view.box("pitch");
        layout.governorSwitch = view.box("governor");
        layout.pushButtons = {view.box("rpmDown"), view.box("rpmUp"), view.box("pitchDown"), view.box("pitchUp")};
        return layout;
    }

    inline Document& switchboard(Surface surface, std::shared_ptr<Document>& document, const std::vector<DialogControl>& controls,
                              float& scroll, float wheel = 0) {
        if (!document) document = std::make_shared<Document>("electric.rml");
        auto& view = *document;
#ifndef ENGINE_VULKAN_VIEW
        view.style("board", "full", true);
        view.show("supply", false);
#endif
        view.repeat("circuit", controls.size());
        for (size_t i = 0; i < controls.size(); ++i) {
            const auto& item = controls[i];
            const auto id = std::to_string(i);
            view.text("label"+id, item.label);
            view.text("reading"+id, item.text);
            view.style("breaker"+id, "toggle", item.kind == DialogKind::toggle);
            view.style("breaker"+id, "enabled", item.value > 0);
            view.style("breaker"+id, "dim", item.value < 0);
        }
        view.update(surface.width, surface.height, surface.mouse);
        if (!controls.empty()) scroll -= wheel * view.box("circuit0").height;
        view.show("scroll", view.scroll("circuit-list", scroll));
        view.update(surface.width, surface.height, surface.mouse);
        return view;
    }

    inline Document& dialogView(Surface surface, Document& view, Vector2 position, const std::vector<DialogControl>& controls, bool editor) {
        view.move("panel", position);
        view.show("close", !editor);
        view.repeat("row", controls.size());
        constexpr std::array kinds{"slider", "toggle", "button", "cycle", "readout"};
        for (std::size_t i = 0; i < controls.size(); ++i) {
            const auto& c = controls[i];
            const auto suffix = std::to_string(i);
            const auto row = "row" + suffix;
            for (std::size_t k = 0; k < kinds.size(); ++k)
                view.style(row, kinds[k], k == std::size_t(c.kind));
            view.style(row, "wide", !*c.label);
            const bool indicator = c.kind == DialogKind::readout || c.kind == DialogKind::toggle;
            view.style(row, "lit", indicator && c.value > 0);
            view.style(row, "dim", indicator && (c.value < 0 || (c.kind == DialogKind::toggle && !c.value)));
            view.text("label"+suffix, c.label);
            view.text("value"+suffix, c.text);
            if (c.kind == DialogKind::slider)
                view.percent("fill"+suffix, c.maximum > c.minimum ? (c.value-c.minimum)/(c.maximum-c.minimum) : 0);
        }
        view.update(surface.width, surface.height, surface.mouse);
        return view;
    }

}
