#pragma once
#include "common/performance.hpp"
#include "engine/combustion_engine.hpp"
#include "layout/gauge_ranges.hpp"

namespace SimulatorSandbox::performance {
    // Operate the installed engine (including its edited plumbing, governor,
    // electrical supply and live CFD coupling), not a parallel surrogate.
    class Run {
        using Engine = CombustionEngine<float>;
        using Totals = Engine::DynoTotals;
        Profile result;
        std::size_t index = 0;
        Atmosphere original;
        float throttle{}, mixture{}, governor{}, radiator{};
        bool ground{}, battery{}, pump{}, engaged{}, high{}, slow{}, assisted{};
        std::vector<bool> magnetos;
        std::optional<Engine::PropellerPitchStatus> pitch;
        Totals start, last, sample;
        float priorRPM{}, priorPower{};
        int stable = 0;
        bool measuring = false;
        int quality = 0;

        void configure(Engine& e, Atmosphere& air) {
            const auto& p = result.points[index];
            air.pressure_kPa = p.pressure;
            e.setAtmosphere(air);
            e.setThrottle(p.throttle);
            if (p.governor > 0) e.setPropellerGovernorEngineRPM(p.governor);
            if (e.getSuperchargerStatus()) {
                e.setSuperchargerHighGear(p.boost == 2);
                e.setSuperchargerEngaged(p.boost != 0);
            }
            // A one-way test-stand starter, never connected during measurement.
            assisted = e.getCranckshaftRPM() < 350 && p.throttle > 0;
            if (assisted) e.setCrankingDrive(e.getMagnetoCount() == 1 ? 145.f : 65.f, 4000.f);
            start = last = e.performanceTotals();
            priorRPM = priorPower = 0;
            stable = quality = 0;
            measuring = false;
        }
    public:
        const Profile& measurements() const { return result; }
        bool active() const { return index < result.points.size(); }
        Progress progress() const {
            if (!active()) return {};
            return {int(index), int(result.points.size()), result.points[index],
                    assisted ? "STARTING" : measuring ? "MEASURING" : "SETTLING"};
        }
        void begin(Engine& e, Atmosphere& air, const std::string& name, const EngineGaugeRanges& ranges,
                   std::size_t intake) {
            original = air;
            throttle = e.getThrottle();
            mixture = e.getMixture();
            slow = e.isCrankingDriveEngaged();
            pump = e.isFuelPumpEnabled();
            pitch = e.getPropellerPitchStatus();
            const bool variable = pitch && pitch->variablePitch;
            const auto blower = e.getSuperchargerStatus();
            result = {name, timestamp(), air.temperature_C, mixture > 0 ? mixture : .8f,
                grid(air, variable ? ranges.tachometerGreenFrom_rpm : 0,
                     variable ? ranges.governorMaximum_rpm : 0, bool(blower),
                     blower && e.getSuperchargerParameters().fixedDrive,
                     blower && e.getSuperchargerParameters().permanentDrive)};
            index = 0;
            if (blower) { engaged = blower->engaged; high = blower->highGear; }
            if (variable) {
                governor = e.getPropellerGovernorEngineRPM();
                e.setPropellerPitchMode(PropellerPitchMode::constantSpeed);
            }
            if (const auto electric = e.getElectricalStatus()) {
                battery = electric->batteryMaster;
                ground = electric->groundPower;
                e.setBatteryMaster(true);
                e.setGroundPower(true);
            }
            if (const auto cooling = e.getCoolantState()) {
                radiator = cooling->radiatorOpening;
                e.setRadiatorOpening(1);
            }
            magnetos.clear();
            for (std::size_t i = 0; i < e.getMagnetoCount(); ++i) {
                magnetos.push_back(e.getMagnetoEnabled(i));
                e.setMagnetoEnabled(i, true);
            }
            e.setFuelPumpEnabled(true);
            e.setMixture(result.mixture);
            e.releaseCrankingDrive();
            e.recordPerformance(intake);
            configure(e, air);
        }

        void restore(Engine& e, Atmosphere& air) {
            e.recordPerformance(std::nullopt);
            e.releaseCrankingDrive();
            if (slow) e.setCrankingDrive(1.04719755f, 4000);
            air = original;
            e.setAtmosphere(air);
            e.setThrottle(throttle);
            e.setMixture(mixture);
            e.setFuelPumpEnabled(pump);
            if (e.getCoolantState()) e.setRadiatorOpening(radiator);
            for (std::size_t i = 0; i < magnetos.size(); ++i) e.setMagnetoEnabled(i, magnetos[i]);
            if (e.getElectricalStatus()) {
                e.setBatteryMaster(battery);
                e.setGroundPower(ground);
            }
            if (e.getSuperchargerStatus()) {
                e.setSuperchargerEngaged(engaged);
                e.setSuperchargerHighGear(high);
            }
            if (pitch && pitch->variablePitch) {
                e.setPropellerGovernorEngineRPM(governor);
                e.setPropellerPitchMode(pitch->mode);
                e.setPropellerCommandedPitchOffset_rad(pitch->commandedPitchOffset_rad);
            }
            index = result.points.size();
        }

        bool advance(Engine& e, Atmosphere& air, Archive& archive) {
            if (!active()) return false;
            const auto now = e.performanceTotals();
            const auto age = now.time - start.time;
            if (assisted) {
                if (age >= 1.5) {
                    e.releaseCrankingDrive();
                    assisted = false;
                    start = last = e.performanceTotals();
                }
                return false;
            }
            constexpr double rpm = 30 / std::numbers::pi;
            if (!measuring) {
                const double dt = now.time - last.time;
                if (dt < 1) return false;
                const float speed = float((now.crank-last.crank) * rpm / dt);
                const float power = float((now.work-last.work) / (1000*dt));
                const bool steady = std::abs(speed-priorRPM) < std::max(15.f, .015f*std::abs(speed)) &&
                    std::abs(power-priorPower) < std::max(.03f, .04f*std::abs(power));
                stable = steady ? stable+1 : 0;
                priorRPM = speed;
                priorPower = power;
                last = now;
                if (age >= 4 && (stable >= 2 || age >= 15)) {
                    measuring = true;
                    sample = now;
                    quality = stable >= 2 ? 0 : 1;
                }
                return false;
            }
            const double dt = now.time - sample.time;
            if (dt < 2) return false;
            auto& p = result.points[index++];
            p.seconds = float(dt);
            p.rpm = float((now.crank-sample.crank)*rpm/dt);
            p.propRPM = float((now.prop-sample.prop)*rpm/dt);
            p.power = float((now.work-sample.work)/(1000*dt));
            p.fuel = float((now.fuel-sample.fuel)*3600/dt);
            p.thrust = float((now.impulse-sample.impulse)/dt);
            p.manifold = float((now.manifold-sample.manifold)/dt);
            p.pitch = float((now.pitch-sample.pitch)*180/std::numbers::pi/dt);
            p.quality = p.rpm < 150 ? 2 : quality;
            if (active()) {
                configure(e, air);
                return false;
            }
            restore(e, air);
            archive.save(std::move(result));
            return true;
        }
    };
}
