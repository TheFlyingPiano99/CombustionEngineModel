#pragma once
#include "editor/engine_editor.hpp"
#include "workshop/dialogue.hpp"
#include <format>

namespace SimulatorSandbox::workshop {
    // Identify hardware by its simulation role, never by a drawing label, an
    // engine preset or the order in which the designer added the parts.
    template<class T>
    Dialogue::Line componentComment(const EngineLayout<T>& layout, engine_editor::PartRef part) {
        using enum engine_editor::PartKind;
        if (!engine_editor::exists(layout, part)) return {};
        const auto i = part.index;
        switch (part.kind) {
        case cylinder: {
            const auto& c = layout.cylinders[i];
            return {std::format("See the piston in cylinder {}?", c.number),
                    std::format("That's a {:.4g} mm bore and a {:.4g} mm stroke.", c.bore_m * 1000, c.stroke_m * 1000)};
        }
        case valve: {
            const auto& v = layout.valves[i];
            return {v.exhaust ? "The exhaust valve lets the burnt gases out."
                              : "The intake valve lets a fresh charge in.",
                    std::format("The cam lifts this one up to {:.4g} mm.", v.maxLift_m * 1000)};
        }
        case pipe:
            switch (layout.pipes[i].role) {
            case PipeRole::airInlet: return {"Here's where we draw in fresh air.", "Thin air means less oxygen per gulp."};
            case PipeRole::intake: return {"Follow this intake passage.", "A tight bend here can restrict airflow."};
            case PipeRole::exhaust:
                if (layout.pipes[i].outlet)
                    return {"That's an exhaust outlet.", "Those pressure pulses are what we hear!"};
                return {"Follow the pulse in that exhaust pipe.", "It travels down this pipe faster than the gas."};
            case PipeRole::transfer: return {"That's a transfer passage.", "Fresh charge rushes in as the port opens."};
            case PipeRole::fuelSupply: return {"That's a fuel line.", "I'd check the joints here for leaks."};
            case PipeRole::coolantJacket: return {"See how close the coolant jacket sits?", "It picks up heat right at the cylinder."};
            case PipeRole::coolantBypass: return {"Here's the coolant bypass.", "It's a shortcut around the radiator."};
            case PipeRole::coolant: return {"That's a coolant line.", "Trace it to see where the heat goes."};
            case PipeRole::oil: return {"That's an oil line.", "Cold, thick oil has a harder time flowing."};
            }
            break;
        case shaft:
            switch (layout.shafts[i].role) {
            case ShaftRole::crankshaft: return {"Watch the crankshaft as the piston moves.", "The rod turns that push into torque."};
            case ShaftRole::camshaft: return {"See the lobes on the camshaft?", "Their shape sets how the valves open."};
            case ShaftRole::propeller: return {"That's the propeller shaft.", "It has to spin up every blade on the hub."};
            case ShaftRole::starter: return {"Follow the starter shaft.", "It carries the first turn to the crank."};
            case ShaftRole::accessory: return {"There's an accessory drive shaft.", "Its load comes out of our engine power."};
            }
            break;
        case bearing: return {"That bearing keeps the shaft in line.", "A little wear here can make quite a knock."};
        case vessel:
            switch (layout.vessels[i].role) {
            case VesselRole::oilTank: return {"Here's the oil tank.", "I always check the level before a run."};
            case VesselRole::oilPump: return {"That's the oil pump.", "It keeps fresh oil moving to the bearings."};
            case VesselRole::oilCooler: return {"That's the oil cooler.", "It keeps the oil from getting too thin."};
            case VesselRole::coolantPump: return {"Here's the coolant pump.", "Without circulation, hot spots can form."};
            case VesselRole::radiator: return {"That's the radiator.", "A good breeze helps carry the heat away."};
            case VesselRole::headerTank: return {"That's the coolant header tank.", "Warm coolant needs room to expand."};
            case VesselRole::injectionPump: return {"Mechanical injection pump.", "It meters a timed shot into each cylinder."};
            case VesselRole::carburettor: return {"Here's the carburettor.", "It meters fuel into the incoming air."};
            case VesselRole::fuelPump: return {"Here's the engine's fuel pump.", "It has to keep up when we open the throttle."};
            }
            break;
        case gear:
            return {std::format("I count {} teeth on this timing gear.", layout.gears[i].teeth),
                    "Off by one tooth and the valves open late or early."};
        case starter: return {"That's the starter flywheel.", "Spin it up first, then engage the crank."};
        case reductionGear: {
            const auto& gear = *layout.reductionGear;
            return {std::format("I count {} planets in this reduction gear.", gear.planetCount),
                    "They let the prop turn slower than the crank."};
        }
        case supercharger: return {"That's the supercharger.", "It packs in more air, but costs shaft power."};
        case governor: return {"Here's the propeller governor.", "It meters oil to change the blade pitch."};
        case electricDevice:
            switch (layout.electricDevices[i].role) {
            case ElectricDeviceRole::battery: return {"Here's the battery.", "Watch its voltage when the starter kicks in."};
            case ElectricDeviceRole::groundPower: return {"That's our ground power connection.", "We can run tests without draining the battery."};
            case ElectricDeviceRole::generator: return {"Here's the generator.", "Making electricity costs us a bit of torque."};
            case ElectricDeviceRole::bus: return {"See that bus bar?", "It shares power between connected circuits."};
            case ElectricDeviceRole::starterMotor: return {"That's the starter motor.", "It needs a hefty burst of current."};
            case ElectricDeviceRole::instruments: return {"Here's the instrument supply.", "Even reading a gauge can take a little power."};
            case ElectricDeviceRole::fuelPump: return {"That's the electric fuel boost pump.", "We can build fuel pressure before cranking."};
            case ElectricDeviceRole::primingPump: return {"That's the oil priming pump.", "I like to get oil moving before we crank."};
            case ElectricDeviceRole::coolantPump: return {"Here's the electric coolant pump.", "It can circulate coolant with the crank still."};
            case ElectricDeviceRole::accessoryLoad: return {"That's an accessory load.", "Switching it on draws current from the bus."};
            }
            break;
        case wire:
            return {std::format("This wire's cross section is {:.4g} sq mm.", layout.wires[i].crossSection_m2 * 1e6),
                    "A thicker wire loses less voltage at a given load."};
        case none: return {};
        }
        return {"Let's trace its connections.", "What would change if we took it out?"};
    }
}
