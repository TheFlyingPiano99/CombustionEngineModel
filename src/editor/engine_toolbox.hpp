#pragma once
#include "editor/engine_editor.hpp"

namespace SimulatorSandbox::engine_editor {
    enum class Tool { load, wire, oilCooler, radiator };

    struct ToolboxEdit {
        Tool tool;
        PartKey from{}, to{};
        DevicePin fromPin = DevicePin::a, toPin = DevicePin::a;
    };

    inline void apply(EngineLayout<float>& layout, const ToolboxEdit& edit) {
        using Point = LayoutPoint<float>;
        const auto freePosition = [&](Point half) {
            Point position{0, 0, -0.12f};
            for (const auto& part : layout.vessels) {
                position[1] = std::max(position[1], part.centre_m[1] + part.halfSize_m[1]);
            }
            for (const auto& part : layout.electricDevices) {
                position[1] = std::max(position[1], part.centre_m[1] + part.halfSize_m[1]);
            }
            for (const auto& cylinder : layout.cylinders) {
                // The mount clearance is based on the existing external hardware envelope.
                position[1] = std::max(position[1], cylinder.bore_m);
            }
            position[1] += half[1] + 0.15f;
            return position;
        };
        if (edit.tool == Tool::load) {
            constexpr Point half{0.045f, 0.026f, 0.025f};
            addElectricDevice(layout, ElectricDeviceRole::accessoryLoad, freePosition(half), half);
            return;
        }
        const auto from = resolve(layout, edit.from), to = resolve(layout, edit.to);
        if (!from || !to || from == to) throw std::invalid_argument("Choose two different existing components");
        if (edit.tool == Tool::wire) {
            if (from->kind != PartKind::electricDevice || to->kind != PartKind::electricDevice) {
                throw std::invalid_argument("Wires must join electrical devices");
            }
            for (const auto& wire : layout.wires) {
                if ((wire.from == from->index && wire.to == to->index
                     && wire.fromPin == edit.fromPin && wire.toPin == edit.toPin) ||
                    (wire.from == to->index && wire.to == from->index
                     && wire.fromPin == edit.toPin && wire.toPin == edit.fromPin)) {
                    throw std::invalid_argument("These terminals are already connected");
                }
            }
            addWire(layout, from->index, to->index, 2.5f, edit.fromPin, edit.toPin);
            return;
        }
        const bool cooling = edit.tool == Tool::radiator;
        const auto group = cooling ? view_settings::XRayGroup::coolant : view_settings::XRayGroup::oil;
        if (from->kind != PartKind::pipe || to->kind != PartKind::pipe ||
            groupOf(layout, *from) != group || groupOf(layout, *to) != group) {
            throw std::invalid_argument(cooling ? "Choose two different coolant pipes" : "Choose two different oil pipes");
        }
        const auto& feed = layout.pipes[from->index];
        const auto& returned = layout.pipes[to->index];
        const auto inletTap = feed.pointAt_m(0.5f * feed.length_m());
        const auto outletTap = returned.pointAt_m(0.5f * returned.length_m());
        const Point half = cooling ? Point{0.035f, 0.14f, 0.12f} : Point{0.03f, 0.095f, 0.065f};
        const auto centre = freePosition(half);
        layout.vessels.push_back({cooling ? VesselRole::radiator : VesselRole::oilCooler, centre, half});
        const float diameter = cooling ? 0.018f : 0.009f;
        const Point inlet{centre[0], centre[1], centre[2] + half[2]}, outlet{centre[0], centre[1], centre[2] - half[2]};
        const auto pipeRole = cooling ? PipeRole::coolant : PipeRole::oil;
        layout.pipes.push_back({pipeRole, std::nullopt,
                                {inletTap, {inletTap[0], inlet[1], inletTap[2]}, inlet}, diameter});
        layout.pipes.push_back({pipeRole, std::nullopt,
                                {outlet, {outletTap[0], outlet[1], outletTap[2]}, outletTap}, diameter});
    }
}
