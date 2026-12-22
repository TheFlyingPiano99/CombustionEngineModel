#pragma once
#include <cmath>
#include <cstddef>
#include <format>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>
#include "engine/combustion_engine.hpp"
#include "editor/engine_editor.hpp"
#include "editor/engine_toolbox.hpp"
#include "ui/gui.hpp"

/*
    The engine editor dialog's model: which part is selected (kept by its PartKey so it is found again after the
    layout is rebuilt), the engine's design and the layout changes made to it, the rows the dialog shows and what
    each row's arrows or button do. The caller applies those actions to the engine: a layout change through
    CombustionEngine::setLayout, a design change by rebuilding the engine from its document (see build).
*/
namespace engine_editor {
    class Panel {
    public:
        struct ResetDesign {};
        // What a row's arrows or button ask for; monostate for a reading.
        using Action = std::variant<std::monostate, Adjustment, DesignParameter, ResetDesign>;

        explicit Panel(const Design<float>& reference = {}) { reset(reference); }

        // A new engine type: its loaded design, no layout changes and nothing selected.
        void reset(const Design<float>& loadedDesign) {
            reference = design = loadedDesign;
            edits.clear();
            key.reset();
            shown.reset();
        }
        const Design<float>& getDesign() const { return design; }
        std::size_t editCount() const { return edits.size(); }

        // A fresh assembly for the current design with the layout changes replayed onto it; changes that no
        // longer fit are dropped (and returned as a count).
        template<class Engine, class Create>
        std::pair<Engine, std::size_t> build(Create&& create) {
            auto engine = create(design);
            std::size_t dropped = 0;
            std::erase_if(edits, [&](const auto& edit) {
                const auto previous = engine.getEngineLayout();
                auto layout = *previous;
                try {
                    std::visit([&](const auto& change) { apply(layout, change); }, edit);
                } catch (const std::invalid_argument&) {
                    ++dropped;
                    return true;
                }
                // Subsequent PartKeys refer to the solver's rebuilt layout, including its radiator ordering.
                try {
                    engine.setLayout(std::move(layout));
                } catch (const std::invalid_argument&) {
                    engine.setLayout(*previous);
                    ++dropped;
                    return true;
                }
                return false;
            });
            return {std::move(engine), dropped};
        }

        // Follows the view's selection; a part picked there is remembered by its key.
        void follow(const EngineLayout<float>& layout, std::optional<PartRef> selected) {
            if (selected != shown) {
                shown = selected;
                key = selected ? std::optional(keyOf(layout, *selected)) : std::nullopt;
            }
        }
        // The selected part in a rebuilt layout, for the view.
        std::optional<PartRef> relocate(const EngineLayout<float>& layout) {
            shown = key ? resolve(layout, *key) : std::nullopt;
            if (!shown) {
                key.reset();
            }
            return shown;
        }

        // What the row the dialog showed last asks for.
        Action action(std::size_t row) const { return row < actions.size() ? actions[row] : Action{}; }
        // The selected part's layout change, steps of it.
        std::optional<LayoutEdit> edit(Adjustment adjustment, int steps) const {
            if (adjustment == Adjustment::castingDensity) {
                return LayoutEdit{{}, adjustment, steps};
            }
            if (!key) {
                return std::nullopt;
            }
            return LayoutEdit{*key, adjustment, steps};
        }
        // Remembers a change the engine took, merged with the one before when it continues it.
        void record(const LayoutEdit& change) {
            auto* previous = edits.empty() ? nullptr : std::get_if<LayoutEdit>(&edits.back());
            if (previous && previous->part == change.part && previous->adjustment == change.adjustment) {
                previous->steps += change.steps;
                if (previous->steps == 0) {
                    edits.pop_back();
                }
            } else {
                edits.push_back(change);
            }
        }
        // One step of the design; throws std::invalid_argument beyond reason.
        void stepDesign(DesignParameter parameter, int steps) { step(design, reference, parameter, steps); }
        void resetDesign() {
            design = reference;
            edits.clear();
        }
        void record(const ToolboxEdit& edit) { edits.push_back(edit); }
        std::optional<DeleteEdit> deletion() const {
            return key ? std::optional{DeleteEdit{*key}} : std::nullopt;
        }
        void record(const DeleteEdit& edit) {
            edits.push_back(edit);
            key.reset();
            shown.reset();
        }

        // The dialog's rows for the selected part, or for the whole block with nothing selected. The state gives
        // live readings and may be empty.
        template<class Engine>
        EditorReading read(const Engine& engine, const EngineSceneState<float>* state) {
            rows.clear();
            actions.clear();
            const auto layoutPointer = engine.getEngineLayout();
            const auto& layout = *layoutPointer;
            if (layoutPointer != analysedLayout) {
                analysedLayout = layoutPointer;
                oilReport = engine.getFluidCircuit(fluid_circuit::Circuit::oil);
                coolantReport = engine.getFluidCircuit(fluid_circuit::Circuit::coolant);
            }
            const auto part = key ? resolve(layout, *key) : std::nullopt;
            EditorReading reading;
            reading.title = part ? partName(layout, *part) : "ENGINE BLOCK";
            if (part) {
                partRows(engine, layout, *part, state);
                if (const char* note = placementNote(layout, *part)) {
                    readout("PLACEMENT", note);
                }
                for (const auto adjustment : adjustments(layout, *part)) {
                    adjustmentRow(layout, *part, adjustment);
                }
                if (part->kind == PartKind::cylinder) {
                    designRows();
                }
            } else {
                readout("", "SELECT A PART IN EITHER VIEW", -1);
                blockRows(engine, layout);
                designRows();
                readout("CHANGES", std::format("{} LAYOUT, DESIGN {}", edits.size(),
                                               design == reference ? "AS BUILT" : "CHANGED"));
                row("", "RESET DESIGN", EditorRow::Kind::button, ResetDesign{});
            }
            if (part) {
                const auto mass = engine.getBlockMassProperties();
                readout("BLOCK MASS", mass ? std::format("{:.1f} KG", mass->mass_kg) : "-");
            }
            reading.rows = rows;
            return reading;
        }

    private:
        Design<float> reference, design;
        std::vector<std::variant<LayoutEdit, ToolboxEdit, DeleteEdit>> edits;
        std::optional<PartKey> key;
        std::optional<PartRef> shown;
        std::vector<EditorRow> rows;
        std::vector<Action> actions;
        std::shared_ptr<const EngineLayout<float>> analysedLayout;
        fluid_circuit::Report oilReport, coolantReport;

        static constexpr float degree = std::numbers::pi_v<float> / 180;

        void row(std::string label, std::string value, EditorRow::Kind kind, Action action, int state = 0) {
            rows.push_back({std::move(label), std::move(value), kind, state});
            actions.push_back(action);
        }
        void readout(std::string label, std::string value, int state = 0) {
            row(std::move(label), std::move(value), EditorRow::Kind::readout, {}, state);
        }

        static std::string millimetres(const LayoutPoint<float>& p) {
            return std::format("{:+.0f} {:+.0f} {:+.0f} MM", p[0] * 1000, p[1] * 1000, p[2] * 1000);
        }
        static std::string contents(const EngineSceneState<float>::Gas& gas) {
            const char* what = gas.burning                ? "BURNING"
                               : gas.fuelFraction > 0.02f  ? "FUEL CHARGE"
                               : gas.exhaustFraction > 0.3f ? "EXHAUST"
                                                            : "AIR";
            return std::format("{}  {:.0f} K", what, gas.temperature_K);
        }
        void circuitRow(const fluid_circuit::Report& report, const char* label) {
            if (report.empty()) {
                return;
            }
            readout(label, report.sound() ? "SOUND" : report.problems.front(), report.sound() ? 0 : 1);
        }
        void onLoopRow(std::size_t vessel) {
            for (const auto* report : {&oilReport, &coolantReport}) {
                if (std::ranges::find(report->vessels, vessel) != report->vessels.end()) {
                    const bool flows = report->flowsThrough(vessel);
                    readout("ON LOOP", flows ? "FLUID FLOWS THROUGH" : "DEAD END", flows ? 0 : 1);
                }
            }
        }

        template<class Engine>
        void partRows(const Engine& engine, const EngineLayout<float>& layout, PartRef part,
                      const EngineSceneState<float>* state) {
            switch (part.kind) {
            case PartKind::cylinder: {
                const auto& c = layout.cylinders[part.index];
                readout("BORE X STROKE", std::format("{:.1f} X {:.1f} MM", c.bore_m * 1000, c.stroke_m * 1000));
                readout("ROD", std::format("{:.0f} MM", c.rodLength_m * 1000));
                readout("BANK", std::format("{:+.0f} DEG", c.bankAngle_rad / degree));
                if (state && part.index < state->cylinderGas.size()) {
                    readout("CHAMBER", contents(state->cylinderGas[part.index]),
                            state->cylinderGas[part.index].burning ? 1 : 0);
                }
                break;
            }
            case PartKind::pipe: {
                const auto& pipe = layout.pipes[part.index];
                readout("BORE X LENGTH", std::format("{:.1f} X {:.0f} MM", pipe.diameter_m * 1000, pipe.length_m() * 1000));
                const auto endpoints = [&](const fluid_circuit::Report& report) {
                    const auto found = std::ranges::find(report.pipes, part.index);
                    if (found == report.pipes.end()) return;
                    const auto describe = [&](fluid_circuit::Port port) -> std::string {
                        using Kind = fluid_circuit::Port::Kind;
                        switch (port.kind) {
                        case Kind::vessel: return partName(layout, {PartKind::vessel, port.index});
                        case Kind::pipe: return partName(layout, {PartKind::pipe, port.index});
                        case Kind::engine: return "ENGINE GALLERY";
                        case Kind::none: return "NOT CONNECTED";
                        }
                        return "NOT CONNECTED";
                    };
                    const auto& ends = report.ports[std::size_t(found - report.pipes.begin())];
                    readout("ROUTE START", describe(ends.front()));
                    readout("ROUTE END", describe(ends.back()));
                };
                if (pipe.pipeId) {
                    readout("PRESSURE", std::format("{:.1f} KPA", engine.getPipeComponentState(*pipe.pipeId).getPressure_kPa()));
                    if (state && part.index < state->pipeGas.size()) {
                        readout("CONTENTS", contents(state->pipeGas[part.index]), state->pipeGas[part.index].burning ? 1 : 0);
                    }
                }
                if (fluid_circuit::inCircuit(pipe.role, fluid_circuit::Circuit::oil)) {
                    endpoints(oilReport);
                    circuitRow(oilReport, "OIL CIRCUIT");
                } else if (fluid_circuit::inCircuit(pipe.role, fluid_circuit::Circuit::coolant)) {
                    endpoints(coolantReport);
                    circuitRow(coolantReport, "COOLANT CIRCUIT");
                }
                if (state && part.index < state->liquidSpans.size() && !state->liquidSpans[part.index].empty()) {
                    const auto& spans = state->liquidSpans[part.index];
                    readout("ENDS", std::format("{:+.1f} / {:+.1f} KPA",
                        spans.front().fromPressure_Pa * 0.001f, spans.back().toPressure_Pa * 0.001f));
                    const auto [low, high] = std::ranges::minmax_element(spans, {}, &EngineSceneState<float>::LiquidSpan::flow_m3_s);
                    readout("FLOW", low == high ? std::format("{:+.2f} L/MIN", low->flow_m3_s * 60000)
                        : std::format("{:+.2f} TO {:+.2f} L/MIN", low->flow_m3_s * 60000, high->flow_m3_s * 60000));
                }
                break;
            }
            case PartKind::shaft: {
                const auto& shaft = layout.shafts[part.index];
                float length = 0;
                for (int k = 0; k < 3; ++k) {
                    length += (shaft.to_m[k] - shaft.from_m[k]) * (shaft.to_m[k] - shaft.from_m[k]);
                }
                readout("DIAMETER X LENGTH", std::format("{:.0f} X {:.0f} MM", shaft.radius_m * 2000, std::sqrt(length) * 1000));
                readout("SPEED RATIO", std::format("{:.3f}", shaft.speedRatio));
                break;
            }
            case PartKind::bearing: {
                const auto& bearing = layout.bearings[part.index];
                readout("DIAMETER X WIDTH", std::format("{:.0f} X {:.0f} MM", bearing.radius_m * 2000, bearing.length_m * 1000));
                break;
            }
            case PartKind::vessel: {
                const auto& vessel = layout.vessels[part.index];
                readout("SIZE", millimetres({2 * vessel.halfSize_m[0], 2 * vessel.halfSize_m[1], 2 * vessel.halfSize_m[2]}));
                if (vessel.role == VesselRole::radiator) {
                    readout("FACE AREA", std::format("{:.3f} M2 IN THE CFD", engine.getRadiatorFaceArea_m2()));
                }
                if (vessel.role == VesselRole::oilCooler) {
                    readout("COOLING", engine.isOilCoolerConnected() ? "IN THE OIL LOOP" : "BYPASSED",
                            engine.isOilCoolerConnected() ? 0 : 1);
                }
                onLoopRow(part.index);
                break;
            }
            case PartKind::gear: {
                const auto& gear = layout.gears[part.index];
                readout("TEETH X PITCH DIA", std::format("{} X {:.0f} MM", gear.teeth, gear.radius_m * 2000));
                readout("SPEED RATIO", std::format("{:+.3f}", gear.speedRatio));
                break;
            }
            case PartKind::starter: {
                const auto& starter = *layout.starter;
                readout("FLYWHEEL", std::format("{:.0f} X {:.0f} MM", starter.flywheelRadius_m * 2000, starter.flywheelWidth_m * 1000));
                if (state && state->starter) {
                    readout("SPEED", std::format("{:.0f} RPM", state->starter->flywheelSpeed_rad_s * 30 / std::numbers::pi_v<float>));
                }
                break;
            }
            case PartKind::reductionGear: {
                const auto& gear = *layout.reductionGear;
                readout(gear.pinionTeeth ? "PINION / WHEEL" : "SUN / RING", std::format("{:.0f} / {:.0f} MM", gear.sunRadius_m * 2000, gear.ringRadius_m * 2000));
                if (gear.pinionTeeth) readout("TEETH", std::format("{} / {}  RATIO {:.3f}", gear.pinionTeeth, gear.drivenTeeth, gear.ratio()));
                else readout("PLANETS", std::format("{}  RATIO {:.3f}", gear.planetCount, gear.ratio()));
                break;
            }
            case PartKind::electricDevice: {
                const auto& device = layout.electricDevices[part.index];
                readout("SIZE", millimetres({2 * device.halfSize_m[0], 2 * device.halfSize_m[1], 2 * device.halfSize_m[2]}));
                if (state && state->electrics && part.index < state->electrics->deviceVoltage_V.size()) {
                    const bool live = state->electrics->deviceEnergised[part.index];
                    readout("VOLTAGE", live ? std::format("{:.1f} V", state->electrics->deviceVoltage_V[part.index]) : "DEAD",
                            live ? 0 : -1);
                }
                break;
            }
            case PartKind::wire: {
                const auto& wire = layout.wires[part.index];
                const auto describe = [&](std::size_t device, DevicePin terminal) {
                    return partName(layout, {PartKind::electricDevice, device})
                        + (terminal == DevicePin::a ? " (PIN A)" : " (PIN B)");
                };
                readout("TERMINAL A", describe(wire.from, wire.fromPin));
                readout("TERMINAL B", describe(wire.to, wire.toPin));
                const float resistance = ElectricalSystem<float>::copperResistivity_Ohm_m
                                         * wire.length_m() / wire.crossSection_m2;
                readout("LENGTH", std::format("{:.0f} MM", wire.length_m() * 1000));
                readout("RESISTANCE", std::format("{:.2f} MILLIOHM", resistance * 1000));
                if (state && state->electrics && part.index < state->electrics->wireCurrent_A.size()) {
                    const float current = state->electrics->wireCurrent_A[part.index];
                    readout("CURRENT", std::format("{:+.1f} A", current));
                    readout("ENDS", std::format("{:+.2f} / {:+.2f} V", state->electrics->wireVoltageFrom_V[part.index],
                                                state->electrics->wireVoltageTo_V[part.index]));
                }
                break;
            }
            case PartKind::valve: {
                const auto& valve = layout.valves[part.index];
                readout("CYLINDER", std::to_string(layout.cylinders[valve.cylinder].number));
                if (state && part.index < state->valveLift_m.size()) {
                    readout("LIFT", std::format("{:.1f} / {:.1f} MM", 1000 * state->valveLift_m[part.index],
                                               1000 * valve.maxLift_m));
                }
                break;
            }
            case PartKind::governor:
                if (state && state->governor) {
                    const auto& g = *state->governor;
                    const float degrees = 180 / std::numbers::pi_v<float>;
                    readout("CONTROL", g.automatic ? "CONSTANT SPEED" : "MANUAL PITCH");
                    readout("DRIVE", std::format("{:.0f} PROP RPM", state->propellerSpeed_rad_s * 30 / std::numbers::pi_v<float>));
                    readout("TARGET", g.automatic ? std::format("{:.0f} CRANK RPM", g.targetRPM)
                                                 : std::format("{:.1f} DEG", g.command_rad * degrees));
                    readout("BLADE ANGLE", std::format("{:.1f} DEG", g.bladeAngle_rad * degrees));
                    readout("OIL SUPPLY", layout.governor->oilPort ? "ENGINE GALLERY" : "HUB RESERVOIR");
                    readout("PUMP", std::format("{:.2f} L/MIN", g.pumpFlow_m3_s * 60000));
                    readout("RAM", std::format("{:+.2f} L/MIN", g.ramFlow_m3_s * 60000));
                }
                break;
            case PartKind::supercharger:
                if (state && state->supercharger) {
                    readout("IMPELLER SPEED", std::format("{:.0f} RPM",
                        state->supercharger->impellerSpeed_rad_s * (30 / std::numbers::pi_v<float>)));
                }
                break;
            case PartKind::none: break;
            }
        }

        void adjustmentRow(const EngineLayout<float>& layout, PartRef part, Adjustment adjustment) {
            const auto centre = [&]() -> LayoutPoint<float> { return placement(layout, part).value_or(LayoutPoint<float>{}); };
            const bool onAxis = part.kind == PartKind::bearing || part.kind == PartKind::gear
                                || part.kind == PartKind::reductionGear;
            const auto halfSize = [&]() -> LayoutPoint<float> {
                return part.kind == PartKind::vessel ? layout.vessels[part.index].halfSize_m
                                                     : layout.electricDevices[part.index].halfSize_m;
            };
            const auto stepper = [&](std::string label, std::string value) {
                row(std::move(label), std::move(value), EditorRow::Kind::stepper, adjustment);
            };
            switch (adjustment) {
            case Adjustment::moveX:
                stepper(part.kind == PartKind::gear ? "SLIDE TRAIN FORE / AFT"
                        : onAxis                    ? "SLIDE FORE / AFT"
                                                    : "MOVE FORE / AFT",
                        std::format("X {:+.0f} MM", centre()[0] * 1000));
                break;
            case Adjustment::moveY: stepper("MOVE LEFT / RIGHT", std::format("Y {:+.0f} MM", centre()[1] * 1000)); break;
            case Adjustment::moveZ: stepper("MOVE UP / DOWN", std::format("Z {:+.0f} MM", centre()[2] * 1000)); break;
            case Adjustment::size: {
                const auto h = halfSize();
                stepper("SIZE", std::format("{:.0f} L", 8000 * h[0] * h[1] * h[2]));
                break;
            }
            case Adjustment::turn:
                if (part.kind == PartKind::starter) {
                    const auto c = centre();
                    stepper("SWING ROUND CRANK", std::format("{:+.0f} DEG FROM TOP", std::atan2(c[1], c[2]) / degree));
                } else {
                    stepper("TURN", "QUARTER TURNS");
                }
                break;
            case Adjustment::diameter:
                stepper("BORE", std::format("{:.1f} MM", layout.pipes[part.index].diameter_m * 1000));
                break;
            case Adjustment::crossSection:
                stepper("GAUGE", std::format("{:.2f} MM2", layout.wires[part.index].crossSection_m2 * 1e6f));
                break;
            case Adjustment::castingDensity:
                stepper("CASTING", std::format("{:.0f} KG/M3", layout.castingDensity_kg_m3));
                break;
            }
        }

        template<class Engine>
        void blockRows(const Engine& engine, const EngineLayout<float>& layout) {
            if (const auto mass = engine.getBlockMassProperties()) {
                readout("MASS", std::format("{:.1f} KG", mass->mass_kg));
                readout("CENTRE OF MASS", millimetres(mass->centre_m));
                const auto& j = mass->momentOfInertia_kgm2;
                readout("INERTIA X Y Z", std::format("{:.2f} {:.2f} {:.2f} KGM2", j[0], j[1], j[2]));
            }
            adjustmentRow(layout, {}, Adjustment::castingDensity);
            circuitRow(oilReport, "OIL CIRCUIT");
            circuitRow(coolantReport, "COOLANT CIRCUIT");
        }

        void designRows() {
            const auto stepper = [&](std::string label, std::string value, DesignParameter parameter) {
                row(std::move(label), std::move(value), EditorRow::Kind::stepper, parameter);
            };
            stepper("BORE", std::format("{:.1f} MM", design.bore_m * 1000), DesignParameter::bore);
            stepper("STROKE", std::format("{:.1f} MM", design.stroke_m * 1000), DesignParameter::stroke);
            stepper("ROD / STROKE", std::format("{:.2f}", design.rodRatio), DesignParameter::rodRatio);
            if (design.bankAngle_rad) {
                stepper("BANK ANGLE", std::format("{:.0f} DEG", *design.bankAngle_rad / degree),
                        DesignParameter::bankAngle);
            }
            stepper("COMPRESSION", std::format("{:.2f} : 1", design.compressionRatio), DesignParameter::compressionRatio);
            stepper("PISTON MASS", std::format("{:.3f} KG", design.pistonMass_kg), DesignParameter::pistonMass);
        }
    };
}
