#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <vector>
#include "engine_layout.hpp"

/*
    The engine's DC electrical system. Every device of the layout is one node of an earth-return circuit: the
    engine's metal is the return conductor, so a device only needs a wire to its live pole. Wires join the
    nodes with the resistance of their routed copper. Each step the node voltages are solved from Kirchhoff's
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
    bool energised = false;   // wired to a switched-on source
    bool switchable = false;  // a load behind its own switch
    bool switchedOn = true;
    T motorSpeed = T(0);      // a pump's speed over its rated speed
};

template<class T>
struct ElectricalStatus {
    std::vector<ElectricDeviceStatus<T>> devices;   // in layout order
    std::vector<T> wireCurrents_A;                  // per wire, from its first device to its second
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
    T hangarLampLight = T(0);                       // light output over the lamp's rated output
};

template<class T>
class ElectricalSystem {
public:
    static constexpr T copperResistivity_Ohm_m = T(1.72e-8);
    static constexpr T minimumWireLength_m = T(0.05);
    // A running pump's back EMF over its supply: the rest of the supply drives the running current through the
    // armature, so standing it draws 1 / (1 - pumpBackEmf) times its running current.
    static constexpr T pumpBackEmf = T(0.85);

    explicit ElectricalSystem(const ElectricalParameters<T>& parameters)
        : parameters(parameters), charge(parameters.batteryInitialCharge) {
        parameters.validate();
        roleSwitch.fill(true);
        roleSwitch[std::size_t(ElectricDeviceRole::primingPump)] = false;
        roleSwitch[std::size_t(ElectricDeviceRole::coolantPump)] = false;
        lampLight = lampTarget(openCartVoltage_V());
    }

    const ElectricalParameters<T>& getParameters() const { return parameters; }

    // At most one device of each role; the wires must join existing, different devices.
    void setLayout(std::vector<ElectricDeviceLayout<T>> newDevices, std::vector<WireLayout<T>> newWires) {
        for (std::size_t i = 0; i < newDevices.size(); ++i) {
            for (std::size_t j = 0; j < i; ++j) {
                if (newDevices[i].role == newDevices[j].role) {
                    throw std::invalid_argument("The electrical system has two devices of the same role");
                }
            }
        }
        for (const auto& wire : newWires) {
            if (wire.from >= newDevices.size() || wire.to >= newDevices.size() || wire.from == wire.to) {
                throw std::invalid_argument("A wire must join two different existing devices");
            }
            if (!(wire.crossSection_m2 > T(0))) {
                throw std::invalid_argument("A wire needs a positive cross-section");
            }
        }
        devices = std::move(newDevices);
        wires = std::move(newWires);
        voltages.assign(devices.size(), T(0));
        deviceCurrents.assign(devices.size(), T(0));
        motorSpeeds.assign(devices.size(), T(0));
        wireCurrents.assign(wires.size(), T(0));
        generatorOnline = false;
    }

    const std::vector<ElectricDeviceLayout<T>>& getDevices() const { return devices; }
    const std::vector<WireLayout<T>>& getWires() const { return wires; }

    T wireResistance_Ohm(std::size_t wire) const {
        const auto& w = wires.at(wire);
        return copperResistivity_Ohm_m * std::max(w.length_m(), minimumWireLength_m) / w.crossSection_m2;
    }

    void setBatteryMaster(bool on) { batteryMaster = on; }
    void setGroundPower(bool connected) { groundPower = connected; }
    void setGeneratorField(bool on) { generatorField = on; }
    bool getBatteryMaster() const { return batteryMaster; }
    bool getGroundPower() const { return groundPower; }
    bool getGeneratorField() const { return generatorField; }
    void switchOff() {
        batteryMaster = groundPower = generatorField = false;
        field = T(0);
        roleSwitch.fill(false);
    }
    T getBatteryCharge() const { return charge; }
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
        return role == ElectricDeviceRole::fuelPump || role == ElectricDeviceRole::primingPump
               || role == ElectricDeviceRole::coolantPump;
    }
    void setLoadSwitch(ElectricDeviceRole role, bool on) {
        if (!isSwitchable(role)) {
            throw std::invalid_argument("Only a load has its own switch");
        }
        roleSwitch[std::size_t(role)] = on;
    }
    bool getLoadSwitch(ElectricDeviceRole role) const { return !isSwitchable(role) || roleSwitch[std::size_t(role)]; }
    bool hasDevice(ElectricDeviceRole role) const { return find(role).has_value(); }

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
            stepLamp(timeStep_s, openCartVoltage_V());
            return T(0);
        }
        const T emf_V = generatorEmf_V();
        if (!generatorField || !generator) {
            generatorOnline = false;
        } else if (!generatorOnline && emf_V > voltages[*generator] + parameters.cutOutCloseMargin_V) {
            generatorOnline = true;
        }

        bool limited = false;
        cartBlocked = false;
        std::vector<bool> motorOpen(n, false);
        for (int attempt = 0; attempt < 8; ++attempt) {
            solve(limited, motorOpen);
            bool changed = false;
            if (generator && generatorOnline) {
                const T current_A = (emf_V - voltages[*generator]) / parameters.generatorArmatureResistance_Ohm;
                if (!limited && current_A > parameters.generatorMaxCurrent_A) {
                    limited = changed = true;
                } else if (!limited && current_A < -parameters.cutOutReverseCurrent_A) {
                    generatorOnline = false;
                    changed = true;
                }
            }
            if (socket && groundPower && !cartBlocked && deviceCurrents[*socket] < T(0)) {
                cartBlocked = changed = true;   // the cart's rectifier blocks a current back into it
            }
            for (std::size_t i = 0; i < n; ++i) {
                // A motor would generate: a pump's or the winding motor's brushes lift off its commutator.
                if (!motorOpen[i] && isMotor(i) && deviceCurrents[i] > T(0)) {
                    motorOpen[i] = changed = true;
                }
            }
            if (!changed) {
                break;
            }
        }
        currentLimited = limited;

        if (battery) {
            const T current_A = deviceCurrents[*battery];
            charge = std::clamp(charge - current_A * timeStep_s / (parameters.batteryCapacity_Ah * T(3600)), T(0), T(1));
        }
        generatorTorque_Nm = T(0);
        if (generator && generatorOnline && generatorSpeed_rad_s > T(1)) {
            const T power_W = emf_V * deviceCurrents[*generator];
            const T shaft_W = power_W > T(0) ? power_W / parameters.generatorEfficiency
                                             : power_W * parameters.generatorEfficiency;
            generatorTorque_Nm = -shaft_W / generatorSpeed_rad_s * parameters.generatorDriveRatio
                                 * (crankSpeed_rad_s < T(0) ? T(-1) : T(1));
        }
        // A pump runs up toward the speed its voltage supports and coasts down when switched off or dead.
        const T spin = -std::expm1(-timeStep_s / parameters.pumpSpinUpTime_s);
        for (std::size_t i = 0; i < n; ++i) {
            if (isPump(devices[i].role)) {
                const T target = getLoadSwitch(devices[i].role)
                    ? std::clamp(voltages[i] / parameters.nominalVoltage_V, T(0), T(1.25)) : T(0);
                motorSpeeds[i] += spin * (target - motorSpeeds[i]);
            }
        }
        cartCurrent_A = socket && groundPower ? deviceCurrents[*socket] : T(0);
        stepLamp(timeStep_s, lampVoltage_V());
        return generatorTorque_Nm;
    }

    // The winding motor's supply over the nominal voltage, for InertiaStarter::setMotorSupply.
    T starterSupplyFraction() const {
        const auto starter = find(ElectricDeviceRole::starterMotor);
        return starter && getLoadSwitch(ElectricDeviceRole::starterMotor)
            ? std::max(T(0), voltages[*starter]) / parameters.nominalVoltage_V : T(0);
    }

    bool hasStarterMotor() const { return find(ElectricDeviceRole::starterMotor).has_value(); }

    // The hangar's lamp, on the ground power cart's terminals: its voltage and its filament's light over its
    // rated light (which lags the voltage by the tungsten's heat).
    T getHangarLampVoltage_V() const { return lampVoltage_V(); }
    T getHangarLampLight() const { return lampLight; }

    // Devices with a wire path to a switched-on source (whatever the source's voltage).
    std::vector<bool> energisedDevices() const {
        std::vector<bool> reached(devices.size(), false);
        std::vector<std::size_t> stack;
        for (std::size_t i = 0; i < devices.size(); ++i) {
            if (sourceOn(i)) {
                reached[i] = true;
                stack.push_back(i);
            }
        }
        while (!stack.empty()) {
            const std::size_t at = stack.back();
            stack.pop_back();
            for (const auto& wire : wires) {
                const std::size_t other = wire.from == at ? wire.to : wire.to == at ? wire.from : devices.size();
                if (other < devices.size() && !reached[other]) {
                    reached[other] = true;
                    stack.push_back(other);
                }
            }
        }
        return reached;
    }

    ElectricalStatus<T> getStatus() const {
        ElectricalStatus<T> status;
        const auto energised = energisedDevices();
        for (std::size_t i = 0; i < devices.size(); ++i) {
            const auto role = devices[i].role;
            status.devices.push_back({role, voltages[i], deviceCurrents[i], energised[i], isSwitchable(role),
                                      getLoadSwitch(role), motorSpeeds[i]});
        }
        status.wireCurrents_A = wireCurrents;
        if (const auto bus = find(ElectricDeviceRole::bus)) {
            status.busVoltage_V = voltages[*bus];
        }
        status.batteryCharge = charge;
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
        status.groundPower = groundPower;
        status.generatorField = generatorField;
        status.generatorOnline = generatorOnline;
        status.currentLimited = currentLimited;
        status.generatorField = generatorField;
        status.regulatorContactsClosed = contactsClosed;
        status.groundPowerCurrent_A = cartCurrent_A;
        status.hangarLampVoltage_V = lampVoltage_V();
        status.hangarLampLight = lampLight;
        return status;
    }

    // The field current over its full value.
    T getGeneratorFieldFraction() const { return field; }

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
        return isPump(devices[i].role) || (devices[i].role == ElectricDeviceRole::starterMotor && winding);
    }

    T batteryEmf_V() const {
        return T(parameters.batteryCells) * (T(1.95) + T(0.17) * charge);
    }

    T batteryResistance_Ohm() const {
        const T empty = T(1) - charge;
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
        return parameters.hangarLampPower_W / (v * v);
    }
    T openCartVoltage_V() const {
        return parameters.groundPowerVoltage_V / (T(1) + parameters.groundPowerResistance_Ohm * lampConductance_S());
    }
    T cartResistance_Ohm() const {
        return parameters.groundPowerResistance_Ohm / (T(1) + parameters.groundPowerResistance_Ohm * lampConductance_S());
    }
    T lampVoltage_V() const {
        return openCartVoltage_V() - cartCurrent_A * cartResistance_Ohm();
    }
    T lampTarget(T voltage_V) const {
        return std::pow(std::max(T(0), voltage_V) / parameters.groundPowerVoltage_V, T(3.4));   // tungsten
    }
    void stepLamp(T timeStep_s, T voltage_V) {
        lampLight += -std::expm1(-timeStep_s / parameters.lampFilamentTime_s) * (lampTarget(voltage_V) - lampLight);
    }

    bool sourceOn(std::size_t i) const {
        switch (devices[i].role) {
        case ElectricDeviceRole::battery: return batteryMaster;
        case ElectricDeviceRole::groundPower: return groundPower;
        case ElectricDeviceRole::generator: return generatorOnline;
        default: return false;
        }
    }

    /*
        Every device is a Norton equivalent to earth, a conductance G and an injected current J (the current it
        drives into its node is J - G V); the wires are conductances between nodes. A tiny leak to earth keeps
        unpowered islands solvable at 0 V.
    */
    void solve(bool generatorLimited, const std::vector<bool>& motorOpen) {
        const std::size_t n = devices.size();
        std::vector<T> a(n * n, T(0));
        std::vector<T> g(n, T(0));
        std::vector<T> j(n, T(0));
        const T nominal = parameters.nominalVoltage_V;
        const auto pump = [&](std::size_t i, T power_W) {
            if (getLoadSwitch(devices[i].role) && !motorOpen[i] && power_W > T(0)) {
                g[i] = power_W / ((T(1) - pumpBackEmf) * nominal * nominal);
                j[i] = pumpBackEmf * nominal * motorSpeeds[i] * g[i];
            }
        };
        for (std::size_t i = 0; i < n; ++i) {
            switch (devices[i].role) {
            case ElectricDeviceRole::battery:
                if (batteryMaster) {
                    g[i] = T(1) / batteryResistance_Ohm();
                    j[i] = batteryEmf_V() * g[i];
                }
                break;
            case ElectricDeviceRole::groundPower:
                if (groundPower && !cartBlocked) {
                    g[i] = T(1) / (cartResistance_Ohm() + parameters.groundPowerCableResistance_Ohm);
                    j[i] = openCartVoltage_V() * g[i];
                }
                break;
            case ElectricDeviceRole::generator:
                if (generatorOnline) {
                    if (generatorLimited) {
                        j[i] = parameters.generatorMaxCurrent_A;
                    } else {
                        g[i] = T(1) / parameters.generatorArmatureResistance_Ohm;
                        j[i] = generatorEmf_V() * g[i];
                    }
                }
                break;
            case ElectricDeviceRole::starterMotor:
                if (winding && !motorOpen[i] && starterStallTorque_Nm > T(0)) {
                    // T = k I with k = V_nom / w_noLoad and R = k V_nom / T_stall: at V_nom the torque line is
                    // T_stall (1 - w / w_noLoad), the inertia starter's own.
                    const T k = nominal / starterNoLoad_rad_s;
                    const T resistance = k * nominal / starterStallTorque_Nm;
                    g[i] = T(1) / resistance;
                    j[i] = k * flywheelSpeed * g[i];
                }
                break;
            case ElectricDeviceRole::instruments:
                if (getLoadSwitch(ElectricDeviceRole::instruments)) {
                    g[i] = parameters.instrumentsLoad_W / (nominal * nominal);
                }
                break;
            case ElectricDeviceRole::fuelPump: pump(i, parameters.fuelPumpPower_W); break;
            case ElectricDeviceRole::primingPump: pump(i, parameters.primingPumpPower_W); break;
            case ElectricDeviceRole::coolantPump: pump(i, parameters.coolantPumpPower_W); break;
            case ElectricDeviceRole::bus:
                break;
            }
            a[i * n + i] = g[i] + T(1e-6);
        }
        std::vector<T> conductance(wires.size());
        for (std::size_t w = 0; w < wires.size(); ++w) {
            conductance[w] = T(1) / wireResistance_Ohm(w);
            const std::size_t p = wires[w].from, q = wires[w].to;
            a[p * n + p] += conductance[w];
            a[q * n + q] += conductance[w];
            a[p * n + q] -= conductance[w];
            a[q * n + p] -= conductance[w];
        }
        std::vector<T> v = j;
        // Gaussian elimination with partial pivoting; the matrix is symmetric positive definite.
        for (std::size_t col = 0; col < n; ++col) {
            std::size_t pivot = col;
            for (std::size_t row = col + 1; row < n; ++row) {
                if (std::abs(a[row * n + col]) > std::abs(a[pivot * n + col])) {
                    pivot = row;
                }
            }
            if (pivot != col) {
                for (std::size_t k = 0; k < n; ++k) {
                    std::swap(a[col * n + k], a[pivot * n + k]);
                }
                std::swap(v[col], v[pivot]);
            }
            for (std::size_t row = col + 1; row < n; ++row) {
                const T factor = a[row * n + col] / a[col * n + col];
                for (std::size_t k = col; k < n; ++k) {
                    a[row * n + k] -= factor * a[col * n + k];
                }
                v[row] -= factor * v[col];
            }
        }
        for (std::size_t col = n; col-- > 0;) {
            T sum = v[col];
            for (std::size_t k = col + 1; k < n; ++k) {
                sum -= a[col * n + k] * v[k];
            }
            v[col] = sum / a[col * n + col];
        }
        voltages = v;
        for (std::size_t i = 0; i < n; ++i) {
            deviceCurrents[i] = j[i] - g[i] * v[i];
        }
        for (std::size_t w = 0; w < wires.size(); ++w) {
            wireCurrents[w] = (v[wires[w].from] - v[wires[w].to]) * conductance[w];
        }
    }

    ElectricalParameters<T> parameters;
    std::vector<ElectricDeviceLayout<T>> devices;
    std::vector<WireLayout<T>> wires;
    std::vector<T> voltages;
    std::vector<T> deviceCurrents;
    std::vector<T> motorSpeeds;
    std::vector<T> wireCurrents;
    std::array<bool, electricDeviceRoleCount> roleSwitch{};
    T charge;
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
    bool groundPower = false;
    bool generatorField = true;
    bool generatorOnline = false;
    bool currentLimited = false;
};
