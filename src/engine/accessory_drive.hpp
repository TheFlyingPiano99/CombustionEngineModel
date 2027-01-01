#pragma once
#include "engine/contact_loss.hpp"

namespace SimulatorSandbox {

namespace cycle {
// Shaft work consumed by the pumps and dynamo. For a closed hydraulic
// circuit the pressure work returns as heat after the loop restrictions.
struct Services {
    double oilPump_J{}, waterPump_J{}, coolerPump_J{}, fuelPump_J{}, fuelLift_J{};
    double generator_J{}, terminal_J{}, generatorHeat_J{};
    double water_m3{}, cooler_m3{};
    double total() const { return oilPump_J+waterPump_J+coolerPump_J+fuelPump_J+generator_J; }
};

template<class T>
class AccessoryDrive {
    using Drawing = engine_document::BasicDocument<T>;
    const Drawing& d;
    std::optional<ElectricalSystem<T>> circuit;
    double terminalTorque{}, generatorTorque{};
public:
    explicit AccessoryDrive(const Drawing& drawing) : d(drawing) {
        if (d.electrical) {
            circuit.emplace(*d.electrical);
            circuit->setLayout(d.layout.electricDevices,d.layout.wires);
            // The lift pump is shaft driven. The auxiliary pumps and
            // starter are independent, initially open electrical branches.
            circuit->setLoadSwitch(ElectricDeviceRole::fuelPump,false);
        }
    }
    const auto& electrical() const { return circuit; }
    void useHostCircuit() { circuit.reset(); }
    auto& vehicleCircuit() { return circuit.value(); }
    void step(double dt, double omega, bool field, bool start = false) {
        if (!circuit) return;
        circuit->setGeneratorField(field);
        if (start) circuit->setStarterMotor(d.starter.value().stallTorque_Nm,d.starter->noLoadSpeed_rpm);
        circuit->step(T(dt),T(omega),start,start ? T(std::max(0.,omega)) : T(0));
        terminalTorque = generatorTorque = 0;
        const double speed = std::abs(omega);
        if (!field || speed*d.electrical->generatorDriveRatio <= 1) return;
        // Use the actual terminals after current limiting. The regulator
        // can reduce the armature emf below its open-circuit value.
        for (const auto& device : circuit->getStatus().devices) {
            if (device.role != ElectricDeviceRole::generator) continue;
            const double current = device.current_A;
            terminalTorque = current*device.voltage_V/speed;
            const double copper = current*current*d.electrical->generatorArmatureResistance_Ohm/speed;
            const double airGap = terminalTorque+copper;
            const double efficiency = d.electrical->generatorEfficiency;
            generatorTorque = airGap > 0 ? airGap/efficiency : airGap*efficiency;
        }
    }
    Services work(double distance, double dt, const ContactLoss<T>& contacts,
                  double waterPickup, double coolerPickup, double benchFlow_m3_s = 0) const {
        Services s;
        const double speed = distance/dt;
        if (d.oil) s.oilPump_J = contacts.galleryPressure_Pa(speed)*d.oil->pumpDisplacement_m3_per_rad*distance;
        const auto water = [&](const CoolantSystemParameters<T>& p,double pickup,double& delivered) {
            // Linear 120 kPa pump curve against the lumped jacket and
            // exchanger resistances used by the hydraulic network.
            const double volume = p.pumpDisplacement_m3_per_rad*distance;
            const double resistance = 6e6+3e6*d.design.stroke_m*d.layout.cylinders.size();
            const double flow = pickup*(volume/dt)/(1+resistance*(volume/dt)/120000.);
            delivered = flow*dt;
            return resistance*flow*flow*dt;
        };
        if (d.coolant && benchFlow_m3_s > 0) {
            // External pump in series. Only the engine pump's positive
            // head at the imposed flow draws work from the crank.
            const double free = d.coolant->pumpDisplacement_m3_per_rad*speed;
            s.water_m3 = benchFlow_m3_s*dt;
            s.waterPump_J = free > 0 ? 120000*std::max(0.,1-benchFlow_m3_s/free)*s.water_m3 : 0;
        } else if (d.coolant) s.waterPump_J = water(*d.coolant,waterPickup,s.water_m3);
        if (d.blower && d.blower->chargeCooling)
            s.coolerPump_J = water(*d.blower->chargeCooling,coolerPickup,s.cooler_m3);
        s.generator_J = generatorTorque*distance;
        s.terminal_J = terminalTorque*distance;
        s.generatorHeat_J = s.generator_J-s.terminal_J;
        return s;
    }
};
}

} // namespace SimulatorSandbox
