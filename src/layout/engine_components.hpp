#pragma once
#include <cmath>
#include <variant>

namespace SimulatorSandbox {

// Hardware descriptions shared by the engine layouts and both views. Operating state and equations
// remain in the gas, hydraulic and electrical solvers.
namespace engine_components {
    enum class Symbol {
        none, pump, generator, motor, valve, butterfly, switchContact, battery, reservoir, exchanger,
        cylinder, intake, exhaust, passage, oilPipe, coolantPipe, fuelLine,
        crankshaft, camshaft, propeller, shaft, bearing, gear, reductionGear, flywheel, supercharger,
        carburettor, bus, instruments, resistor, wire, junction, gallery, gasVolume, governor
    };

    struct Pump {
        enum class Drive { shaft, electric };
        enum class Fluid { fuel, oil, coolant };
        static constexpr auto symbol = Symbol::pump;
        Drive drive;
        Fluid fluid;

        template<class T>
        static T displacementFlow(T displacementPerRadian, T angularSpeed) {
            return displacementPerRadian * std::abs(angularSpeed);
        }

        template<class T>
        static T speedFraction(T angularSpeed, T ratedAngularSpeed) {
            return std::abs(angularSpeed) / ratedAngularSpeed;
        }
    };
    struct Generator {
        static constexpr auto symbol = Symbol::generator;

        template<class T>
        static T crankTorque(T electricalPower, T speed, T driveRatio, T efficiency, T crankSpeed) {
            const T shaftPower = electricalPower > T(0) ? electricalPower / efficiency : electricalPower * efficiency;
            return -shaftPower / speed * driveRatio * (crankSpeed < T(0) ? T(-1) : T(1));
        }
    };
    struct Valve {
        enum class Motion { poppet, butterfly };
        Motion motion;
        constexpr Symbol pictogram() const { return motion == Motion::butterfly ? Symbol::butterfly : Symbol::valve; }
    };
    class Switch {
    public:
        static constexpr auto symbol = Symbol::switchContact;
        constexpr Switch() = default;
        constexpr explicit Switch(bool closed) : closed_(closed) {}
        constexpr bool closed() const { return closed_; }
        constexpr void set(bool closed) { closed_ = closed; }
        constexpr float contactLift() const { return closed_ ? 0.0f : 1.0f; }
    private:
        bool closed_ = false;
    };

    // Simple passive hardware needs a pictogram but no additional component parameters.
    using Hardware = std::variant<Symbol, Pump, Generator, Valve, Switch>;

    inline Symbol symbol(const Hardware& hardware) {
        return std::visit([](const auto& part) {
            if constexpr (requires { part.pictogram(); }) return part.pictogram();
            else if constexpr (requires { part.symbol; }) return part.symbol;
            else return part;
        }, hardware);
    }
}

} // namespace SimulatorSandbox
