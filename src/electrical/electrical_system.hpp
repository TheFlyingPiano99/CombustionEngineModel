#pragma once
#include "electrical/workshop_power.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <vector>
#include "common/circuit_network.hpp"
#include "layout/engine_layout.hpp"

namespace SimulatorSandbox {

/*
    The engine's DC electrical system. Every device has a positive and a return terminal; the engine's
    metal is not part of the circuit. Wires join terminals with the resistance of their routed copper.
    Each step the terminal voltages are solved from Kirchhoff's
    current law, so what is wired to what, and how far apart they sit, decides who gets how much voltage:
    - the battery: an open-circuit voltage that falls with its charge behind an internal resistance that rises
      as it empties, switched by the master relay;
    - the ground power unit (an external 28 V cart) plugged into its socket through a long cable; its output
      rectifier only lets current out of it, and the hangar's lamp hangs on the cart's terminals, so every amp
      the engine draws from the cart dims the lamp;
    - the engine-driven generator: its EMF grows with its speed and its field current, which a vibrating-contact
      regulator switches between full and weakened field to hold the regulated voltage (the field lags behind,
      so the voltage hunts a little about it); it is current limited, and a reverse-current cut-out connects it
      only once it out-pulls the bus (and drops it when the battery starts to motor it); the power it delivers
      loads the crankshaft. Sharing the bus with the stiff cart, the regulator and the cart's rectifier take
      turns holding it, and the cart's current - and the lamp - flickers;
    - the inertia starter's winding motor, a DC motor whose back EMF grows with the flywheel speed;
    - the electric pumps, DC motors that draw a heavy inrush until they spin up;
    - the instruments, a constant resistive load;
    - the bus (junction box), which only joins wires.
    Every load sits behind its own switch (circuit breaker).
*/
template<class T>
struct ElectricalParameters {
    T nominalVoltage_V = T(24);
    unsigned batteryCells = 12;                  // lead-acid, 2 V each
    T batteryCapacity_Ah = T(25);
    T batteryInternalResistance_Ohm = T(0.02);   // when full
    T batteryInitialCharge = T(0.9);
    T groundPowerVoltage_V = T(28);
    T groundPowerResistance_Ohm = T(0.02);
    T generatorRegulatedVoltage_V = T(28.5);
    T generatorRegulationSpeed_rpm = T(2800);    // generator speed at which its EMF reaches regulation
    T generatorMaxCurrent_A = T(60);
    T generatorArmatureResistance_Ohm = T(0.04);
    T generatorEfficiency = T(0.7);
    T generatorDriveRatio = T(1.5);              // generator speed over the crankshaft's
    T cutOutCloseMargin_V = T(0.4);              // EMF over the bus voltage that closes the cut-out
    T cutOutReverseCurrent_A = T(2);             // reverse current that opens it
    T instrumentsLoad_W = T(80);                 // at the nominal voltage
    T fuelPumpPower_W = T(110);                  // running, at the nominal voltage
    T primingPumpPower_W = T(380);
    T coolantPumpPower_W = T(260);
    T pumpSpinUpTime_s = T(0.35);
    T groundPowerCableResistance_Ohm = T(0.008); // cart terminals (where the hangar lamp is tapped) to the socket
    T hangarLampPower_W = T(200);                // at the cart's open-circuit voltage
    T lampFilamentTime_s = T(0.06);              // the tungsten's thermal lag
    T generatorFieldTime_s = T(0.05);            // field winding L / R
    T regulatorHysteresis_V = T(0.5);            // between the regulator's contacts opening and closing
    T regulatorWeakField = T(0.35);              // field fraction with the contacts open (through their resistor)

    void validate() const {
        const auto positive = [](T v) { return std::isfinite(v) && v > T(0); };
        if (!positive(nominalVoltage_V) || batteryCells == 0 || !positive(batteryCapacity_Ah)
            || !positive(batteryInternalResistance_Ohm) || !(batteryInitialCharge >= T(0) && batteryInitialCharge <= T(1))
            || !positive(groundPowerVoltage_V) || !positive(groundPowerResistance_Ohm)
            || !positive(generatorRegulatedVoltage_V) || !positive(generatorRegulationSpeed_rpm)
            || !positive(generatorMaxCurrent_A) || !positive(generatorArmatureResistance_Ohm)
            || !(generatorEfficiency > T(0) && generatorEfficiency <= T(1)) || !positive(generatorDriveRatio)
            || !(cutOutCloseMargin_V >= T(0)) || !(cutOutReverseCurrent_A >= T(0)) || !(instrumentsLoad_W >= T(0))
            || !(fuelPumpPower_W >= T(0)) || !(primingPumpPower_W >= T(0)) || !(coolantPumpPower_W >= T(0))
            || !positive(pumpSpinUpTime_s) || !(groundPowerCableResistance_Ohm >= T(0)) || !(hangarLampPower_W >= T(0))
            || !positive(lampFilamentTime_s) || !positive(generatorFieldTime_s) || !(regulatorHysteresis_V >= T(0))
            || !(regulatorWeakField >= T(0) && regulatorWeakField < T(1))) {
            throw std::invalid_argument("Invalid electrical system parameters");
        }
    }
};

template<class T>
struct ElectricDeviceStatus {
    ElectricDeviceRole role = ElectricDeviceRole::bus;
    T voltage_V = T(0);
    T current_A = T(0);       // out of the device into the wiring (sources positive, loads negative)
    bool energised = false;   // terminals supplied by a source, or this device supplies voltage itself
    bool switchable = false;  // a load behind its own switch
    bool switchedOn = true;
    T motorSpeed = T(0);      // a pump's speed over its rated speed
    T filamentLight = T(0);   // luminous output relative to the rated hot bulb
};

template<class T>
struct ElectricalStatus {
    std::vector<ElectricDeviceStatus<T>> devices;   // in layout order
    std::vector<T> wireCurrents_A;                  // per wire, from its first device to its second
    std::vector<T> wireVoltageFrom_V;              // endpoint potentials relative to this wire's component
    std::vector<T> wireVoltageTo_V;
    T busVoltage_V = T(0);
    T batteryCharge = T(0);                         // 0..1
    T batteryCurrent_A = T(0);                      // discharging positive
    T generatorSpeed_rpm = T(0);
    T generatorCurrent_A = T(0);
    T generatorLoadTorque_Nm = T(0);                // on the crankshaft
    T starterCurrent_A = T(0);
    bool batteryMaster = false;
    bool groundPower = false;
    bool generatorField = false;
    bool generatorOnline = false;                   // cut-out closed
    bool currentLimited = false;
    T generatorFieldFraction = T(0);                // field current over its full value
    bool regulatorContactsClosed = true;
    T groundPowerCurrent_A = T(0);                  // out of the cart
    T hangarLampVoltage_V = T(0);
    T hangarLampCurrent_A = T(0);
    T hangarLampLight = T(0);                       // light output over the lamp's rated output
    T radioVoltage_V = T(0);
    T radioCurrent_A = T(0);
    T primary_A{}, secondary_A{}, rectified_V{}, regulated_V{}, gridPower_W{};
};

template<class T>
class ElectricalSystem {
public:
    static constexpr T copperResistivity_Ohm_m = T(1.72e-8);
    // A running pump's back EMF over its supply: the rest of the supply drives the running current through the
    // armature, so standing it draws 1 / (1 - pumpBackEmf) times its running current.
    static constexpr T pumpBackEmf = T(0.85);

    explicit ElectricalSystem(const ElectricalParameters<T>& parameters)
        : parameters(parameters), charge(parameters.batteryInitialCharge) {
        parameters.validate();
        roleSwitch.fill(engine_components::Switch{true});
        roleSwitch[std::size_t(ElectricDeviceRole::primingPump)].set(false);
        roleSwitch[std::size_t(ElectricDeviceRole::coolantPump)].set(false);
        lampLight = lampTarget(openCartVoltage_V());
    }

    const ElectricalParameters<T>& getParameters() const { return parameters; }

    // At most one device of each role; every wire joins two distinct existing terminals.
    void setLayout(std::vector<ElectricDeviceLayout<T>> newDevices, std::vector<WireLayout<T>> newWires) {
        for (std::size_t i = 0; i < newDevices.size(); ++i) {
            if (std::size_t(newDevices[i].role) >= electricDeviceRoleCount) {
                throw std::invalid_argument("Invalid electrical device role");
            }
            for (std::size_t j = 0; j < i; ++j) {
                if (newDevices[i].role == newDevices[j].role && newDevices[i].role != ElectricDeviceRole::accessoryLoad) {
                    throw std::invalid_argument("The electrical system has two devices of the same role");
                }
            }
        }
        std::vector<CircuitBranch<T>> wireBranches;
        wireBranches.reserve(newWires.size());
        for (const auto& wire : newWires) {
            if (wire.from >= newDevices.size() || wire.to >= newDevices.size() ||
                !validTerminal(wire.fromPin) || !validTerminal(wire.toPin) ||
                (wire.from == wire.to && wire.fromPin == wire.toPin)) {
                throw std::invalid_argument("A wire must join two different existing terminals");
            }
            const T resistance = copperResistivity_Ohm_m * (wire.length_m() / wire.crossSection_m2);
            if (!std::isfinite(wire.crossSection_m2) || !(wire.crossSection_m2 > T(0)) ||
                !std::isfinite(resistance) || !(resistance > T(0))) {
                throw std::invalid_argument("A wire needs a positive finite length and cross-section");
            }
            wireBranches.push_back({node(wire.from, wire.fromPin), node(wire.to, wire.toPin),
                                    resistance, T(0)});
        }
        devices = std::move(newDevices);
        wires = std::move(newWires);
        physicalWires = std::move(wireBranches);
        voltages.assign(devices.size(), T(0));
        energised.assign(devices.size(), false);
        terminalVoltages.assign(devices.size() * 2, T(0));
        deviceCurrents.assign(devices.size(), T(0));
        filaments.assign(devices.size(), Filament{});
        accessoryMotors.assign(devices.size(), MotorLoad{});
        motorSpeeds.assign(devices.size(), T(0));
        wireCurrents.assign(wires.size(), T(0));
        generatorOnline = false;
        currentLimited = false;
        generatorTorque_Nm = T(0);
        cartCurrent_A = T(0);
    }

    const std::vector<ElectricDeviceLayout<T>>& getDevices() const { return devices; }
    const std::vector<WireLayout<T>>& getWires() const { return wires; }

    T wireResistance_Ohm(std::size_t wire) const {
        return physicalWires.at(wire).resistance;
    }

    void setBatteryMaster(bool on) { batteryMaster = on; }
    void setGroundPower(bool connected) { groundPower.set(connected); }
    void setWorkshopRadio(bool on) { workshopRadio = on; }
    void setWorkshopPower(const WorkshopPower& settings) { workshop = settings; }
    void setGeneratorField(bool on) { generatorField = on; }
    // Unlike the pumps, several accessories can share a role, but each
    // filament has its own pair of terminals, switch and thermal history.
    void setFilament(std::size_t device,T ratedWatts,bool closed) {
        if(devices.at(device).role!=ElectricDeviceRole::accessoryLoad ||
           accessoryMotors[device].resistance>0 || !(ratedWatts>T(0)) || !std::isfinite(ratedWatts))
            throw std::invalid_argument("A lamp needs an accessory terminal and positive rated power");
        auto& bulb=filaments[device];
        bulb.watts=ratedWatts;
        bulb.contact.set(closed);
    }
    // Series armature behind a contactor. The overrunning clutch prevents regeneration.
    void setAccessoryMotor(std::size_t device,T resistance,T emf,bool closed) {
        if(devices.at(device).role!=ElectricDeviceRole::accessoryLoad || filaments[device].watts>0 ||
           !(resistance>0) || !(emf>=0) || !std::isfinite(resistance+emf))
            throw std::invalid_argument("Invalid accessory motor terminal or load");
        auto& m=accessoryMotors[device];
        m.resistance=resistance;
        m.emf=emf;
        m.contact.set(closed);
    }
    T busVoltage() const { auto bus=find(ElectricDeviceRole::bus); return bus ? voltages[*bus] : T(0); }
    T motorDraw(std::size_t device) const { return std::max(T(0),-deviceCurrents.at(device)); }
    void switchOff() {
        batteryMaster = generatorField = false;
        groundPower.set(false);
        field = T(0);
        roleSwitch.fill(engine_components::Switch{false});
        for(auto& bulb:filaments) bulb.contact.set(false);
        for(auto& motor:accessoryMotors) motor.contact.set(false);
    }
    void setBatteryCharge(T fraction) { charge = std::clamp(fraction, T(0), T(1)); }

    // The loads' own switches: the winding motor, the instruments and the pumps. The fuel boost pump, starter and
    // instruments start switched on, the priming and auxiliary coolant pumps off. A switch is kept by role, so it
    // stays as it is when the devices are rewired.
    static bool isSwitchable(ElectricDeviceRole role) {
        switch (role) {
        case ElectricDeviceRole::starterMotor:
        case ElectricDeviceRole::instruments:
        case ElectricDeviceRole::fuelPump:
        case ElectricDeviceRole::primingPump:
        case ElectricDeviceRole::coolantPump: return true;
        default: return false;
        }
    }
    static bool isPump(ElectricDeviceRole role) {
        return std::holds_alternative<engine_components::Pump>(hardwareOf(role));
    }
    void setLoadSwitch(ElectricDeviceRole role, bool on) {
        if (!isSwitchable(role)) {
            throw std::invalid_argument("Only a load has its own switch");
        }
        roleSwitch[std::size_t(role)].set(on);
    }
    bool getLoadSwitch(ElectricDeviceRole role) const { return !isSwitchable(role) || roleSwitch[std::size_t(role)].closed(); }

    // A pump's speed over its rated speed (its delivery share), or nothing if the engine has no such pump.
    std::optional<T> pumpSpeed(ElectricDeviceRole role) const {
        if (const auto device = find(role)) {
            return motorSpeeds[*device];
        }
        return std::nullopt;
    }

    // The winding motor's model; the flywheel speed is its own (the motor drives the flywheel directly).
    void setStarterMotor(T stallTorque_Nm, T noLoadSpeed_rpm) {
        starterStallTorque_Nm = stallTorque_Nm;
        starterNoLoad_rad_s = noLoadSpeed_rpm * std::numbers::pi_v<T> / T(30);
    }

    /*
        Solves the circuit for this step, moves the regulator, the pumps and the lamp's filament on and integrates
        the battery charge. Returns the generator's torque on the crankshaft (negative: it brakes it).
    */
    T step(T timeStep_s, T crankSpeed_rad_s, bool starterWinding, T flywheelSpeed_rad_s) {
        const std::size_t n = devices.size();
        generatorSpeed_rad_s = std::abs(crankSpeed_rad_s) * parameters.generatorDriveRatio;
        flywheelSpeed = flywheelSpeed_rad_s;
        winding = starterWinding && getLoadSwitch(ElectricDeviceRole::starterMotor);
        const auto battery = find(ElectricDeviceRole::battery);
        const auto generator = find(ElectricDeviceRole::generator);
        const auto socket = find(ElectricDeviceRole::groundPower);
        stepRegulator(timeStep_s, generator);
        if (n == 0) {
            cartCurrent_A = T(0);
            stepLamp(timeStep_s, openCartVoltage_V());
            return T(0);
        }
        const T emf_V = generatorEmf_V();
        if (!generatorField || !generator) {
            generatorOnline = false;
        } else if (!generatorOnline && emf_V > voltages[*generator] + parameters.cutOutCloseMargin_V) {
            generatorOnline = true;
        }

        cartBlocked = false;
        std::vector<bool> motorOpen(n, false);
        // Each pass can open a motor, the rectifier, or the generator cut-out. Open the motors first:
        // their back EMF must not decide whether the cart or generator has a reverse current.
        for (;;) {
            solve(motorOpen, generator);
            bool openedMotor = false;
            for (std::size_t i = 0; i < n; ++i) {
                // A motor would generate: a pump's or the winding motor's brushes lift off its commutator.
                if (!motorOpen[i] && isMotor(i) && deviceCurrents[i] > T(0)) {
                    motorOpen[i] = openedMotor = true;
                }
            }
            if (openedMotor) {
                continue;
            }
            if (socket && groundPower.closed() && !cartBlocked && deviceCurrents[*socket] < T(0)) {
                cartBlocked = true;   // the cart's rectifier blocks a current back into it
                continue;
            }
            if (generator && generatorOnline && deviceCurrents[*generator] < -parameters.cutOutReverseCurrent_A) {
                generatorOnline = false;
                continue;
            }
            break;
        }

        if (battery) {
            const T current_A = deviceCurrents[*battery];
            charge = std::clamp(charge - double(current_A) * timeStep_s / (parameters.batteryCapacity_Ah * 3600.), 0., 1.);
        }
        generatorTorque_Nm = T(0);
        if (generator && generatorOnline && generatorSpeed_rad_s > T(1)) {
            generatorTorque_Nm = engine_components::Generator::crankTorque(emf_V * deviceCurrents[*generator],
                generatorSpeed_rad_s, parameters.generatorDriveRatio, parameters.generatorEfficiency, crankSpeed_rad_s);
        }
        // A pump runs up toward the speed its voltage supports and coasts down when switched off or dead.
        const T spin = -std::expm1(-timeStep_s / parameters.pumpSpinUpTime_s);
        for (std::size_t i = 0; i < n; ++i) {
            auto& bulb=filaments[i];
            if(bulb.watts>0) {
                // Normalized thermal balance: electrical heating VI and
                // radiative cooling ~T^4. Cold tungsten draws inrush current.
                const T heat=std::max(T(0),-voltages[i]*deviceCurrents[i])/bulb.watts;
                const T t2=bulb.temperature*bulb.temperature;
                bulb.temperature=std::clamp(bulb.temperature+
                    timeStep_s*(heat-t2*t2)/parameters.lampFilamentTime_s,T(0),T(1.2));
            }
            if (isPump(devices[i].role)) {
                const T target = getLoadSwitch(devices[i].role) && energised[i]
                    ? std::clamp(voltages[i] / parameters.nominalVoltage_V, T(0), T(1.25)) : T(0);
                motorSpeeds[i] += spin * (target - motorSpeeds[i]);
            }
        }
        cartCurrent_A = socket && groundPower.closed() ? deviceCurrents[*socket] : T(0);
        stepLamp(timeStep_s, lampVoltage_V());
        return generatorTorque_Nm;
    }

    // The winding motor's supply over the nominal voltage, for InertiaStarter::setMotorSupply.
    T starterSupplyFraction() const {
        const auto starter = find(ElectricDeviceRole::starterMotor);
        return starter && energised[*starter] && getLoadSwitch(ElectricDeviceRole::starterMotor)
            ? std::max(T(0), voltages[*starter]) / parameters.nominalVoltage_V : T(0);
    }

    bool hasStarterMotor() const { return find(ElectricDeviceRole::starterMotor).has_value(); }

    ElectricalStatus<T> getStatus() const {
        ElectricalStatus<T> status;
        for (std::size_t i = 0; i < devices.size(); ++i) {
            const auto role = devices[i].role;
            status.devices.push_back({role, voltages[i], deviceCurrents[i], energised[i], isSwitchable(role),
                                      getLoadSwitch(role), motorSpeeds[i]});
            if(const auto& motor=accessoryMotors[i];motor.resistance>0) {
                status.devices.back().switchable=true;
                status.devices.back().switchedOn=motor.contact.closed();
            }
            const auto& bulb=filaments[i];
            if(bulb.watts>0) {
                auto& d=status.devices.back();
                d.switchable=true;
                d.switchedOn=bulb.contact.closed();
                // Visible tungsten flux varies roughly as V^3.4 at equilibrium.
                d.filamentLight=std::pow(bulb.temperature,T(8.35));
            }
        }
        status.wireCurrents_A = wireCurrents;
        for (const auto& branch : physicalWires) {
            status.wireVoltageFrom_V.push_back(terminalVoltages[branch.from]);
            status.wireVoltageTo_V.push_back(terminalVoltages[branch.to]);
        }
        if (const auto bus = find(ElectricDeviceRole::bus)) {
            status.busVoltage_V = voltages[*bus];
        }
        status.batteryCharge = T(charge);
        if (const auto battery = find(ElectricDeviceRole::battery)) {
            status.batteryCurrent_A = deviceCurrents[*battery];
        }
        status.generatorSpeed_rpm = generatorSpeed_rad_s * T(30) / std::numbers::pi_v<T>;
        if (const auto generator = find(ElectricDeviceRole::generator)) {
            status.generatorCurrent_A = deviceCurrents[*generator];
        }
        status.generatorLoadTorque_Nm = generatorTorque_Nm;
        if (const auto starter = find(ElectricDeviceRole::starterMotor)) {
            status.starterCurrent_A = -deviceCurrents[*starter];
        }
        status.batteryMaster = batteryMaster;
        status.groundPower = groundPower.closed();
        status.generatorFieldFraction = field;
        status.generatorOnline = generatorOnline;
        status.currentLimited = currentLimited;
        status.generatorField = generatorField;
        status.regulatorContactsClosed = contactsClosed;
        status.groundPowerCurrent_A = cartCurrent_A;
        status.hangarLampVoltage_V = lampVoltage_V();
        status.hangarLampCurrent_A = std::max(T(0), status.hangarLampVoltage_V) * lampConductance_S();
        status.hangarLampLight = lampLight;
        status.radioVoltage_V = workshopRadio ? std::max(T(0), lampVoltage_V()) : T(0);
        status.radioCurrent_A = status.radioVoltage_V * radioConductance_S();
        status.rectified_V = bridgeVoltage();
        status.regulated_V = regulatedVoltage();
        status.secondary_A = std::max(T(0), cartCurrent_A) + status.hangarLampCurrent_A + status.radioCurrent_A;
        status.primary_A = status.secondary_A * turnsRatio() / T(0.95); // transformer efficiency
        status.gridPower_W = WorkshopPower::gridVoltage_V * status.primary_A * bridgeFactor;
        return status;
    }

private:
    std::optional<std::size_t> find(ElectricDeviceRole role) const {
        for (std::size_t i = 0; i < devices.size(); ++i) {
            if (devices[i].role == role) {
                return i;
            }
        }
        return std::nullopt;
    }

    bool isMotor(std::size_t i) const {
        return accessoryMotors[i].contact.closed() || isPump(devices[i].role) ||
               (devices[i].role == ElectricDeviceRole::starterMotor && winding);
    }

    T batteryEmf_V() const {
        return T(parameters.batteryCells) * (T(1.95) + T(0.17) * T(charge));
    }

    T batteryResistance_Ohm() const {
        const T empty = T(1) - T(charge);
        return parameters.batteryInternalResistance_Ohm * (T(1) + T(4) * empty * empty);
    }

    // Full field reaches the regulated voltage at the regulation speed; the iron saturates at 2.5 times that.
    T generatorEmf_V() const {
        if (!generatorField) {
            return T(0);
        }
        const T regulation_rad_s = parameters.generatorRegulationSpeed_rpm * std::numbers::pi_v<T> / T(30);
        return field * parameters.generatorRegulatedVoltage_V * std::min(generatorSpeed_rad_s / regulation_rad_s, T(2.5));
    }

    // The regulator's coil senses the generator's terminals (its EMF while the cut-out is open): its contacts
    // open above the regulated voltage and close below it, and the field current follows with its lag.
    void stepRegulator(T timeStep_s, std::optional<std::size_t> generator) {
        const T sensed_V = generator && generatorOnline ? voltages[*generator] : generatorEmf_V();
        const T half = T(0.5) * parameters.regulatorHysteresis_V;
        if (contactsClosed && sensed_V > parameters.generatorRegulatedVoltage_V + half) {
            contactsClosed = false;
        } else if (!contactsClosed && sensed_V < parameters.generatorRegulatedVoltage_V - half) {
            contactsClosed = true;
        }
        const T target = !generatorField ? T(0) : contactsClosed ? T(1) : parameters.regulatorWeakField;
        field += -std::expm1(-timeStep_s / parameters.generatorFieldTime_s) * (target - field);
    }

    // The cart's EMF with its lamp: a Thevenin source behind the cart's resistance in parallel with the lamp.
    T lampConductance_S() const {
        const T v = parameters.groundPowerVoltage_V;
        return !workshop.lamp ? T(0) : parameters.hangarLampPower_W / (v * v);
    }
    T radioConductance_S() const {
        const T v = parameters.groundPowerVoltage_V;
        // Heater and receiver idle draw plus estimated amplifier power at nominal programme level.
        return workshopRadio ? (T(15) + T(20) * workshop.volume * workshop.volume) / (v * v) : T(0);
    }
    T cartLoadFactor() const {
        return T(1) + parameters.groundPowerResistance_Ohm * (lampConductance_S() + radioConductance_S());
    }
    // Choke-input full-wave bridge, continuous conduction. The low-voltage
    // winding is tapped for the engine profile. Two diodes conduct at a time.
    T turnsRatio() const {
        return (parameters.groundPowerVoltage_V > T(20) ? T(36) : T(20)) * workshop.tap / T(230);
    }
    // Continuous choke current gives a square line current in phase with
    // the sinusoidal voltage. Its true power factor is 2 sqrt(2) / pi.
    static constexpr T bridgeFactor = T(0.900316316);
    T bridgeVoltage() const {
        return std::max(T(0), bridgeFactor * WorkshopPower::gridVoltage_V * turnsRatio() - T(2) * workshop.diode);
    }
    T regulatedVoltage() const {
        return std::clamp(bridgeVoltage() - T(1), T(0), parameters.groundPowerVoltage_V * T(workshop.trim));
    }
    T openCartVoltage_V() const {
        return regulatedVoltage() / cartLoadFactor();
    }
    T cartResistance_Ohm() const {
        return parameters.groundPowerResistance_Ohm / cartLoadFactor();
    }
    T lampVoltage_V() const {
        return openCartVoltage_V() - cartCurrent_A * cartResistance_Ohm();
    }
    T lampTarget(T voltage_V) const {
        return !workshop.lamp ? T(0) : std::pow(std::max(T(0), voltage_V) / parameters.groundPowerVoltage_V, T(3.4));   // tungsten
    }
    void stepLamp(T timeStep_s, T voltage_V) {
        lampLight += -std::expm1(-timeStep_s / parameters.lampFilamentTime_s) * (lampTarget(voltage_V) - lampLight);
    }

    static bool validTerminal(DevicePin terminal) {
        return terminal == DevicePin::a || terminal == DevicePin::b;
    }

    static std::size_t node(std::size_t device, DevicePin terminal) {
        return 2 * device + (terminal == DevicePin::b ? 1 : 0);
    }

    void solve(const std::vector<bool>& motorOpen, const std::optional<std::size_t> generator) {
        const std::size_t n = devices.size();
        auto branches = physicalWires;
        std::vector<std::size_t> deviceBranches(n, std::size_t(-1));
        const auto addDevice = [&](std::size_t i, T resistance, T emf = T(0)) {
            deviceBranches[i] = branches.size();
            // Device branch follows discharge: internal current goes from return to positive.
            branches.push_back({node(i, DevicePin::b), node(i, DevicePin::a),
                                resistance, emf});
        };
        const T nominal = parameters.nominalVoltage_V;
        const auto pump = [&](std::size_t i, T power_W) {
            if (getLoadSwitch(devices[i].role) && !motorOpen[i] && power_W > T(0)) {
                addDevice(i, (T(1) - pumpBackEmf) * nominal * nominal / power_W,
                          pumpBackEmf * nominal * motorSpeeds[i]);
            }
        };
        for (std::size_t i = 0; i < n; ++i) {
            switch (devices[i].role) {
            case ElectricDeviceRole::battery:
                if (batteryMaster && (charge>0 || generatorOnline || groundPower.closed())) {
                    addDevice(i, batteryResistance_Ohm(), batteryEmf_V());
                }
                break;
            case ElectricDeviceRole::groundPower:
                if (groundPower.closed() && !cartBlocked) {
                    addDevice(i, cartResistance_Ohm() + parameters.groundPowerCableResistance_Ohm, openCartVoltage_V());
                }
                break;
            case ElectricDeviceRole::generator:
                if (generatorOnline) {
                    addDevice(i, parameters.generatorArmatureResistance_Ohm, generatorEmf_V());
                }
                break;
            case ElectricDeviceRole::starterMotor:
                if (winding && !motorOpen[i] && starterStallTorque_Nm > T(0) && starterNoLoad_rad_s > T(0)) {
                    // T = k I with k = V_nom / w_noLoad and R = k V_nom / T_stall: at V_nom the torque line is
                    // T_stall (1 - w / w_noLoad), the inertia starter's own.
                    const T k = nominal / starterNoLoad_rad_s;
                    addDevice(i, k * nominal / starterStallTorque_Nm, k * flywheelSpeed);
                }
                break;
            case ElectricDeviceRole::instruments:
                if (getLoadSwitch(ElectricDeviceRole::instruments) && parameters.instrumentsLoad_W > T(0)) {
                    addDevice(i, nominal * nominal / parameters.instrumentsLoad_W);
                }
                break;
            case ElectricDeviceRole::fuelPump:
            case ElectricDeviceRole::primingPump:
            case ElectricDeviceRole::coolantPump: {
                using Fluid = engine_components::Pump::Fluid;
                const auto model = std::get<engine_components::Pump>(hardwareOf(devices[i].role));
                const T power = model.fluid == Fluid::fuel ? parameters.fuelPumpPower_W
                    : model.fluid == Fluid::oil ? parameters.primingPumpPower_W : parameters.coolantPumpPower_W;
                pump(i, power);
                break;
            }
            case ElectricDeviceRole::bus:
                break;
            case ElectricDeviceRole::accessoryLoad: {
                const auto& bulb=filaments[i];
                if(const auto& m=accessoryMotors[i];m.resistance>0) {
                    if(m.contact.closed() && !motorOpen[i]) addDevice(i,m.resistance,m.emf);
                } else if(bulb.watts==0) addDevice(i,nominal*nominal/T(60)); // standard workshop resistor
                else if(bulb.contact.closed())
                    addDevice(i,nominal*nominal/bulb.watts*(T(.1)+T(.9)*bulb.temperature));
                break;
            }
            }
        }
        auto reference = find(ElectricDeviceRole::bus);
        if (!reference) {
            reference = find(ElectricDeviceRole::battery);
        }
        if (reference) {
            *reference = node(*reference, DevicePin::b);
        }
        auto solution = solveCircuitNetwork<T>(2 * n, branches, reference);
        currentLimited = false;
        if (generator && generatorOnline) {
            const auto idx = deviceBranches[*generator];
            const T fullCurrent = solution.flows[idx];
            if (fullCurrent > parameters.generatorMaxCurrent_A) {
                // Current is affine in the effective EMF. Reduce that EMF, leaving the armature
                // resistance in the network, so even a limited generator cannot drive an open circuit.
                const T fullEmf = branches[idx].emf;
                branches[idx].emf = T(0);
                const auto zeroEmf = solveCircuitNetwork<T>(2 * n, branches, reference);
                const T zeroCurrent = zeroEmf.flows[idx];
                const T fraction = (parameters.generatorMaxCurrent_A - zeroCurrent) / (fullCurrent - zeroCurrent);
                branches[idx].emf = fullEmf * std::clamp(fraction, T(0), T(1));
                solution = solveCircuitNetwork<T>(2 * n, branches, reference);
                currentLimited = true;
            }
        }

        const auto noBranch = std::size_t(-1);
        std::vector<bool> powered(2 * n, false);
        const auto source = [&](std::size_t i) {
            return deviceBranches[i] != noBranch &&
                (devices[i].role == ElectricDeviceRole::battery || devices[i].role == ElectricDeviceRole::groundPower ||
                 devices[i].role == ElectricDeviceRole::generator);
        };
        for (std::size_t i = 0; i < n; ++i) {
            if (source(i)) {
                powered[solution.components[node(i, DevicePin::a)]] = true;
            }
        }
        const T displayFloor = T(16) * std::numeric_limits<T>::epsilon() * nominal;
        for (std::size_t i = 0; i < n; ++i) {
            const auto positive = node(i, DevicePin::a);
            const auto negative = node(i, DevicePin::b);
            const auto idx = deviceBranches[i];
            const auto component = solution.components[positive];
            const bool comparable = component == solution.components[negative];
            voltages[i] = comparable ? solution.potentials[positive] - solution.potentials[negative] : T(0);
            deviceCurrents[i] = idx == noBranch ? T(0) : solution.flows[idx];
            energised[i] = source(i) || (comparable && powered[component] &&
                       (idx == noBranch || !solution.bridges[idx]) && std::abs(voltages[i]) > displayFloor);
        }
        terminalVoltages = std::move(solution.potentials);
        wireCurrents.assign(solution.flows.begin(), solution.flows.begin() + wires.size());
    }

    ElectricalParameters<T> parameters;
    std::vector<ElectricDeviceLayout<T>> devices;
    std::vector<WireLayout<T>> wires;
    std::vector<CircuitBranch<T>> physicalWires;
    std::vector<T> voltages;
    std::vector<bool> energised;
    std::vector<T> terminalVoltages;
    std::vector<T> deviceCurrents;
    std::vector<T> motorSpeeds;
    std::vector<T> wireCurrents;
    struct Filament {
        T watts{}, temperature{};
        engine_components::Switch contact{false};
    };
    std::vector<Filament> filaments;
    struct MotorLoad {
        T resistance{},emf{};
        engine_components::Switch contact{false};
    };
    std::vector<MotorLoad> accessoryMotors;
    std::array<engine_components::Switch, electricDeviceRoleCount> roleSwitch{};
    double charge; // Lamp discharge per combustion step is smaller than a float ULP.
    T starterStallTorque_Nm = T(0);
    T starterNoLoad_rad_s = T(1);
    T generatorSpeed_rad_s = T(0);
    T generatorTorque_Nm = T(0);
    T flywheelSpeed = T(0);
    T field = T(1);
    T cartCurrent_A = T(0);
    T lampLight = T(1);
    bool contactsClosed = true;
    bool cartBlocked = false;
    bool winding = false;
    bool batteryMaster = true;
    engine_components::Switch groundPower;
    WorkshopPower workshop;
    bool workshopRadio = false;
    bool generatorField = true;
    bool generatorOnline = false;
    bool currentLimited = false;
};

} // namespace SimulatorSandbox
