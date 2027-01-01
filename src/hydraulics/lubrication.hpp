#pragma once
#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>
#include "common/constants.hpp"
#include "hydraulics/fluid_loss.hpp"
#include "mechanics/crankshaft.hpp"
#include "mechanics/driveshaft.hpp"
#include "layout/engine_components.hpp"
#include "mechanics/transmission.hpp"
#include "gas/valve_connection.hpp"

namespace SimulatorSandbox {

/*
    Engine oil. The viscosity follows the Vogel equation eta = A exp(B / (T - C)) through the two grade points
    (default: SAE 50 aviation oil, 220 cSt at 40 C and 19.5 cSt at 100 C). Above breakdownTemperature the film
    starts to fail (additives burn off, the oil thins and cokes on the liner); at scuffingTemperature, near the
    flash point, no film survives and the contact is metal on metal.
*/
template<class T>
struct EngineOil {
    T viscosity40C_Pas = T(0.194);
    T viscosity100C_Pas = T(0.0172);
    T vogelTemperature_K = T(150);
    T density_kg_m3 = T(880);
    T specificHeat_J_kgK = T(2000);
    T breakdownTemperature_K = T(470);
    T scuffingTemperature_K = T(545);

    T viscosity_Pas(T kelvin) const {
        const T c = vogelTemperature_K;
        const T inverse40 = T(1) / (T(313.15) - c);
        const T inverse100 = T(1) / (T(373.15) - c);
        const T b = std::log(viscosity40C_Pas / viscosity100C_Pas) / (inverse40 - inverse100);
        // Below C + 60 K the oil is a near-solid paste; the clamp keeps the fit finite.
        return viscosity100C_Pas * std::exp(b * (T(1) / (std::max(kelvin, c + T(60)) - c) - inverse100));
    }

    // 0 for a sound film, 1 once the oil has broken down to metal contact.
    T degradation(T kelvin) const {
        const T x = std::clamp((kelvin - breakdownTemperature_K) / (scuffingTemperature_K - breakdownTemperature_K),
                               T(0), T(1));
        return x * x * (T(3) - T(2) * x);
    }

    void validate() const {
        if (!(viscosity40C_Pas > viscosity100C_Pas && viscosity100C_Pas > T(0)) || !(vogelTemperature_K >= T(0))
            || !(vogelTemperature_K < T(250)) || !(density_kg_m3 > T(0)) || !(specificHeat_J_kgK > T(0))
            || !(scuffingTemperature_K > breakdownTemperature_K) || !(breakdownTemperature_K > T(0))) {
            throw std::invalid_argument("Invalid engine oil properties");
        }
    }
};

// Boundary friction shared by every contact (Stribeck curve, mixed regime).
template<class T>
struct BoundaryFriction {
    T oiled = T(0.10);  // boundary contact with an additive film
    T dry = T(0.45);    // unlubricated or scuffed steel / cast iron
};

/*
    Piston, ring pack and skirt against the cylinder liner. The rings press on the liner with their tension plus
    the gas pressure behind the top rings; their friction moves along a Stribeck curve of the Hersey number
    eta |v| / (load per unit ring length): boundary contact at the dead centres, where the piston stops under
    firing pressure, and a hydrodynamic film mid-stroke. The skirt shears its oil film across the running
    clearance. The aluminium piston grows faster than the steel liner, so a hot cylinder closes the clearance;
    below contactClearance the skirt is pressed into the liner (scuffing, then seizure).
    The film temperature is the liner temperature, i.e. the cylinder pipe's wall temperature.
*/
template<class T>
struct PistonLubricationParameters {
    T ringTension_N = T(160);            // whole ring pack
    T ringHeight_m = T(0.0025);          // gas pressure acts behind this much ring face
    T ringCount = T(3);
    T ringHydrodynamic = T(0.2);         // full-film coefficient per sqrt(Hersey number)
    T ringTransition = T(0.02);          // Hersey number where boundary contact has faded to 1/e
    T skirtArea_m2 = T(0.008);           // thrust faces shearing the oil film
    T coldClearance_m = T(0.0002);       // radial, at 293 K
    T pistonExpansion_per_K = T(17e-6);  // silicon-aluminium alloy
    T linerExpansion_per_K = T(12e-6);   // steel liner
    T pistonTemperatureRise_K = T(40);   // skirt above the liner
    T contactClearance_m = T(1e-5);
    T skirtStiffness_N_m = T(2e8);       // interference load once the clearance has closed
    T crankcasePressure_kPa = T(101.325);
    T oilShare = T(0.025);               // per cylinder (oil jet under the piston)
    T linerHeatShare = T(0.6);           // friction heat into the liner, the rest into the oil
    T jetCoolingEffectiveness = T(0.3);  // jet oil approaches the liner temperature by this fraction
};

// Lumped thermal mass of a lubricated part. Its own friction heats it; the oil flowing through carries the heat
// away (the oil leaves at the part temperature), and the part conducts some more into the oil bath around it.
template<class T>
struct PartThermalParameters {
    T heatCapacity_J_K;
    T bathConductance_W_K;
};

// Plain journal bearing: Petroff shear in full film, boundary contact below the Sommerfeld transition.
template<class T>
struct JournalBearingParameters {
    T radius_m;
    T length_m;
    T clearance_m;                       // radial
    T count = T(1);
    T oilShare = T(0.25);                // per bearing set (main bearings) or per cylinder (big ends)
    T transition = T(0.02);              // Sommerfeld number where boundary contact has faded to 1/e
    PartThermalParameters<T> thermal{T(400), T(4)};  // per bearing: shells and the journal under them
};

// Cam lobe and follower of each valve, at camshaft speed. Elastohydrodynamic films leave traction friction.
template<class T>
struct ValveTrainParameters {
    T springPreload_N = T(300);
    T springRate_N_m = T(35000);
    T camBaseRadius_m = T(0.018);
    T followerWidth_m = T(0.016);
    T traction = T(0.03);                // coefficient of a full elastohydrodynamic film
    T transition = T(3e-6);              // Hersey number where boundary contact has faded to 1/e
    T oilShare = T(0.0094);              // per valve
    PartThermalParameters<T> thermal{T(150), T(1.5)};  // per valve: lobe, follower and rocker
};

/*
    Propeller thrust ball bearing (Palmgren): a viscous drag moment M0 = 1e-7 f0 (nu n)^(2/3) dm^3 and a load
    moment M1 = f1 P dm [N mm, nu in cSt, n in rpm, dm in mm], with P the propeller thrust. A starved bearing
    runs on its races with up to four times the load moment.
*/
template<class T>
struct RollingBearingParameters {
    T pitchDiameter_m = T(0.09);
    T viscousFactor = T(2);              // f0, jet lubrication
    T loadFactor = T(0.0015);            // f1, angular contact thrust bearing
    T oilShare = T(0.05);
    PartThermalParameters<T> thermal{T(1500), T(6)};
};

// Reduction gear mesh: friction on the sliding share of the tooth contact, taking the propeller torque.
template<class T>
struct GearMeshParameters {
    T pinionPitchRadius_m = T(0.075);
    T faceWidth_m = T(0.05);
    T slidingRatio = T(0.3);             // mean sliding speed / pitch line speed
    T traction = T(0.04);
    T transition = T(3e-6);
    T oilShare = T(0.05);
    PartThermalParameters<T> thermal{T(4000), T(10)};  // pinion, wheel and their bearings
};

/*
    Dry sump pressure lubrication. A crank-driven positive displacement pump feeds all oil ways in parallel:
    each passes flow = conductance * pressure / eta (laminar clearance flow), so the gallery pressure is
    pump flow * eta / total conductance, capped by the relief valve, which spills the excess back to the tank.
    Cold, viscous oil therefore reaches the relief pressure while little of it gets through to the parts, and
    hot oil gives a low pressure at idle.
    Each fed part keeps an oil film fraction: its feed fills it, the part's motion uses it up (squeezed out and
    flung off), and it drains back to residualFilm while the engine stands, so a cold start begins in boundary
    lubrication. Friction heats each part (its film viscosity follows the part's own temperature) and the liners,
    the oil flowing through the parts and the piston oil jets carry that heat into the oil, and the oil cooler
    gives it to coolerTemperature (the coolant loop) while the crankcase loses a little to the ambient air.
*/
template<class T>
struct OilSystemParameters {
    EngineOil<T> oil{};
    BoundaryFriction<T> boundary{};
    T oilMass_kg = T(10);
    T initialTemperature_K = T(Constants::roomTemperature_Kelvin);
    T pumpDisplacement_m3_per_rad = T(2.65e-6);  // per crankshaft radian
    T primingPumpFlow_m3_s = T(1.5e-4);          // the electric priming pump's at its rated speed, if fitted
    T galleryConductance_m3 = T(3.9e-11);        // all oil ways together
    T reliefPressure_kPa = T(550);
    T coolerConductance_W_K = T(200);
    T coolerTemperature_K = T(Constants::roomTemperature_Kelvin);
    T crankcaseConductance_W_K = T(0);           // oil tank and crankcase walls to the ambient air
    T ambientTemperature_K = T(Constants::roomTemperature_Kelvin);
    T supplyMargin = T(30);                      // full feed / oil the films use up
    T filmBuildUp_rad = T(40);                   // film volume, in crank radians of the part's full feed
    T residualFilm = T(0.3);
    T drainTime_s = T(600);
    PistonLubricationParameters<T> piston{};
    std::optional<JournalBearingParameters<T>> mainBearings;
    std::optional<JournalBearingParameters<T>> rodBearing;  // one per cylinder
    std::optional<ValveTrainParameters<T>> valveTrain = ValveTrainParameters<T>{};
    std::optional<RollingBearingParameters<T>> propellerBearing;
    std::optional<GearMeshParameters<T>> reductionGear;
};

template<class T>
struct CylinderFrictionState {
    T frictionCoefficient;     // smoothed (~0.2 s) ratio of friction to normal load
    T frictionPower_W;         // smoothed
    T linerTemperature_K;
    T clearance_m;             // hot running clearance; <= 0 is interference
    T film;                    // oil film fraction 0..1
    T oilDegradation;          // 0 sound .. 1 broken down
    T rodBearingTemperature_K; // the oil temperature if the engine has no modelled big end bearings
};

// Part temperatures fall back to the oil temperature for parts the engine does not have.
template<class T>
struct LubricationState {
    T oilTemperature_K;
    T oilPressure_kPa;
    T oilFlow_m3_s;            // reaching the parts (the rest spills through the relief valve)
    T oilViscosity_Pas;
    T frictionPower_W;         // all lubricated parts, smoothed
    T coolerHeat_W;            // oil to the oil cooler, smoothed
    T mainBearingTemperature_K;
    T hottestRodBearingTemperature_K;
    T hottestValveTemperature_K;
    T reductionGearTemperature_K;
    T propellerBearingTemperature_K;
    std::vector<CylinderFrictionState<T>> cylinders;
    FluidInventory inventory;
};

template<class T>
class LubricationSystem : public MechanicalComponent<T> {
public:
    LubricationSystem(const OilSystemParameters<T>& parameters, Crankshaft<T>& crankshaft,
                      const std::vector<CrankshaftConnection<T>*>& pistons,
                      const std::vector<ValveConnection<T>*>& valves,
                      Driveshaft<T>* driveshaft, Transmission<T>* transmission)
        : p(parameters), crankshaft(&crankshaft), driveshaft(driveshaft), transmission(transmission),
          coolerTemperature_K(parameters.coolerTemperature_K), oilTemperature_K(parameters.initialTemperature_K) {
        validate();
        T shares = T(0);
        const auto feed = [&](T share) {
            shares += share;
            return Feed{share, p.residualFilm, T(0), p.initialTemperature_K};
        };
        for (auto* link : pistons) {
            auto& cylinder = link->getCylinder();
            PistonState piston{link, &cylinder, &cylinder.getCombustionChamber(), feed(p.piston.oilShare)};
            piston.boreDiameter_m = std::sqrt(T(4) * cylinder.getPistonArea_m2() / std::numbers::pi_v<T>);
            if (p.rodBearing) {
                piston.rod = feed(p.rodBearing->oilShare);
            }
            cylinders.push_back(piston);
        }
        if (p.mainBearings) {
            mains = feed(p.mainBearings->oilShare);
        }
        if (p.valveTrain) {
            for (auto* valve : valves) {
                valveFeeds.push_back({valve, feed(p.valveTrain->oilShare)});
            }
        }
        if (p.propellerBearing && driveshaft) {
            propellerFeed = feed(p.propellerBearing->oilShare);
        }
        if (p.reductionGear && transmission && driveshaft) {
            gearFeed = feed(p.reductionGear->oilShare);
        }
        if (!(shares > T(0))) {
            throw std::invalid_argument("The oil system needs at least one fed part");
        }
        totalShare = shares;
    }

    void calculateForces() override {
        const T omega = crankshaft->getSpeed_rad_s();
        const T angle = crankshaft->getAngle_rad();
        const T galleryViscosity = oilViscosity_Pas();
        const T pumpFlow = pumpDelivery_m3_s();
        pressure_Pa = networkSupply ? networkSupply->pressure_Pa
            : std::min(pumpFlow * galleryViscosity / p.galleryConductance_m3, pumpHead_Pa());
        // The normal bypass returns oil to the tank. A finite return passage
        // adds viscous and inertial head at the pump cover, BEFORE the gallery.
        const T delivered = networkSupply ? networkSupply->pumpFlow_m3_s
                                          : p.galleryConductance_m3 * pressure_Pa / galleryViscosity;
        const double bypass = std::max(0.0, double(pumpFlow - delivered));
        const double rated = 420.0 * p.pumpDisplacement_m3_per_rad;
        const double ratio = bypass / rated;
        const double loss = ratio * (0.18 * ratio + 0.12 * std::min(5.0, galleryViscosity / 0.4));
        coverPressure_Pa = std::min(double(pumpFlow * galleryViscosity / p.galleryConductance_m3),
                                    pumpHead_Pa() + reliefPressure_Pa() * loss);
        bypass_kg_s = bypass * p.oil.density_kg_m3;
        // Flow through an oil way per unit share of the gallery conductance.
        flowPerShare_m3_s = (networkSupply ? networkSupply->galleryFlow_m3_s
                                          : p.galleryConductance_m3 * pressure_Pa / galleryViscosity) / totalShare;
        frictionPowerNow_W = T(0);
        oilHeat_W = T(0);

        T crankTorque = T(0);
        T rodLoadSum_N = T(0);
        for (auto& c : cylinders) {
            const auto [slope, curvature] = c.link->getPistonMotion(angle);
            const T speed = slope * omega;
            const T liner = c.chamber->getWallTemperature_Kelvin();
            const T viscosity = p.oil.viscosity_Pas(liner);
            c.degradation = p.oil.degradation(liner);
            const auto& q = p.piston;
            const T circumference = std::numbers::pi_v<T> * c.boreDiameter_m;
            c.clearance_m = q.coldClearance_m - c.boreDiameter_m * (
                q.pistonExpansion_per_K * (liner + q.pistonTemperatureRise_K - referenceTemperature_K)
                - q.linerExpansion_per_K * (liner - referenceTemperature_K));
            const T gauge_Pa = std::max(T(0), (c.chamber->getPressure_kPa() - q.crankcasePressure_kPa) * T(1000));
            const T ringLoad = q.ringTension_N + gauge_Pa * circumference * q.ringHeight_m;
            const T skirtLoad = q.skirtStiffness_N_m * std::max(T(0), q.contactClearance_m - c.clearance_m);
            const T availability = c.feed.film * (T(1) - c.degradation);
            const T hersey = viscosity * std::abs(speed) * circumference * q.ringCount / ringLoad;
            const T ringCoefficient = boundaryCoefficient(hersey, q.ringTransition, c.feed.film, c.degradation)
                                      + q.ringHydrodynamic * std::sqrt(hersey * availability);
            const T skirtCoefficient = p.boundary.dry + (p.boundary.oiled - p.boundary.dry) * availability;
            const T shear_N = viscosity * std::abs(speed) * q.skirtArea_m2
                              / std::max(c.clearance_m, q.contactClearance_m) * availability;
            const T friction_N = ringCoefficient * ringLoad + skirtCoefficient * skirtLoad + shear_N;
            const T signedFriction_N = friction_N * smoothSign(speed, pistonStictionSpeed_m_s);
            crankTorque -= slope * signedFriction_N;
            c.coefficient = friction_N / (ringLoad + skirtLoad);
            c.power_W = signedFriction_N * speed;
            c.jetCooling_W = c.feed.flow_m3_s * p.oil.density_kg_m3 * p.oil.specificHeat_J_kgK
                             * q.jetCoolingEffectiveness * (liner - T(oilTemperature_K));
            oilHeat_W += (T(1) - q.linerHeatShare) * c.power_W + c.jetCooling_W;
            frictionPowerNow_W += c.power_W;

            const T rodLoad_N = std::abs(c.cylinder->getPistonForce_N()
                                         - c.cylinder->getPistonMass_kg() * curvature * omega * omega);
            rodLoadSum_N += rodLoad_N;
            if (p.rodBearing) {
                crankTorque -= journalTorque(*p.rodBearing, rodLoad_N, omega, c.rod);
            }
        }
        if (p.mainBearings) {
            crankTorque -= journalTorque(*p.mainBearings, rodLoadSum_N / p.mainBearings->count, omega, mains);
        }
        if (p.valveTrain) {
            const auto& v = *p.valveTrain;
            for (auto& valve : valveFeeds) {
                const T viscosity = p.oil.viscosity_Pas(T(valve.feed.temperature_K));
                const T degradation = p.oil.degradation(T(valve.feed.temperature_K));
                const T camRatio = valve.valve->getCamToCrankRatio();
                const T load = v.springPreload_N + v.springRate_N_m * valve.valve->getLift_m();
                const T slideSpeed = std::abs(omega) * camRatio * v.camBaseRadius_m;
                const T hersey = viscosity * slideSpeed * v.followerWidth_m / load;
                const T coefficient = boundaryCoefficient(hersey, v.transition, valve.feed.film, degradation)
                                      + v.traction * valve.feed.film * (T(1) - degradation);
                const T torque = camRatio * coefficient * load * v.camBaseRadius_m
                                 * smoothSign(omega, shaftStictionSpeed_rad_s);
                crankTorque -= torque;
                valve.feed.power_W = torque * omega;
                frictionPowerNow_W += valve.feed.power_W;
            }
        }
        if (p.reductionGear && transmission && driveshaft && transmission->isConnected()) {
            const auto& g = *p.reductionGear;
            const T viscosity = p.oil.viscosity_Pas(T(gearFeed.temperature_K));
            const T degradation = p.oil.degradation(T(gearFeed.temperature_K));
            const T propellerTorque = std::abs(driveshaft->getAerodynamicTorque_Nm());
            const T pinionTorque = propellerTorque / std::abs(transmission->getGearRatio());
            const T toothLoad = std::max(pinionTorque / g.pinionPitchRadius_m, T(1));
            const T hersey = viscosity * std::abs(omega) * g.pinionPitchRadius_m * g.faceWidth_m / toothLoad;
            const T coefficient = boundaryCoefficient(hersey, g.transition, gearFeed.film, degradation)
                                  + g.traction * gearFeed.film * (T(1) - degradation);
            const T torque = coefficient * g.slidingRatio * pinionTorque * smoothSign(omega, shaftStictionSpeed_rad_s);
            crankTorque -= torque;
            gearFeed.power_W = torque * omega;
            frictionPowerNow_W += gearFeed.power_W;
        } else {
            gearFeed.power_W = T(0);
        }
        crankshaft->applyTorque_Nm(crankTorque);

        if (p.propellerBearing && driveshaft) {
            const auto& b = *p.propellerBearing;
            const T viscosity = p.oil.viscosity_Pas(T(propellerFeed.temperature_K));
            const T degradation = p.oil.degradation(T(propellerFeed.temperature_K));
            const T shaftSpeed = driveshaft->getSpeed_rad_s();
            const T kinematic_cSt = viscosity / p.oil.density_kg_m3 * T(1e6);
            const T rpm = std::abs(shaftSpeed) * T(30) / std::numbers::pi_v<T>;
            const T diameter_mm = b.pitchDiameter_m * T(1000);
            const T cube = diameter_mm * diameter_mm * diameter_mm;
            const T viscous_Nmm = kinematic_cSt * rpm >= T(2000)
                ? T(1e-7) * b.viscousFactor * std::pow(kinematic_cSt * rpm, T(2) / T(3)) * cube
                : T(160e-7) * b.viscousFactor * cube;
            const T availability = propellerFeed.film * (T(1) - degradation);
            const T load_Nmm = b.loadFactor * (T(1) + T(3) * (T(1) - availability))
                               * std::abs(driveshaft->getThrust_N()) * diameter_mm;
            const T torque = (viscous_Nmm * propellerFeed.film + load_Nmm) / T(1000)
                             * smoothSign(shaftSpeed, shaftStictionSpeed_rad_s);
            driveshaft->applyTorque_Nm(-torque);
            propellerFeed.power_W = torque * shaftSpeed;
            frictionPowerNow_W += propellerFeed.power_W;
        }
        stepSpeed_rad_s = omega;
    }

    // The electric priming pump's share of its rated flow, added to the engine-driven pump's into the gallery.
    void setPrimingPumpSpeed(T speed) {
        auxiliaryFlow_m3_s = p.primingPumpFlow_m3_s * std::clamp(speed, T(0), T(1.5));
    }

    void updateConfiguration(T dt) override {
        const T demandPerShare = p.pumpDisplacement_m3_per_rad / totalShare * std::abs(stepSpeed_rad_s) / p.supplyMargin;
        const auto updateFilm = [&](Feed& feed) {
            feed.flow_m3_s = feed.share * flowPerShare_m3_s;
            const T volume = feed.share * p.pumpDisplacement_m3_per_rad / totalShare * p.filmBuildUp_rad;
            const T fill = feed.flow_m3_s / volume;
            const T use = feed.share * demandPerShare / volume;
            const T drain = T(1) / p.drainTime_s;
            const T rate = fill + use + drain;
            const T equilibrium = (fill + drain * p.residualFilm) / rate;
            feed.film = equilibrium + (feed.film - equilibrium) * std::exp(-rate * dt);
        };
        const T smoothing = -std::expm1(-dt / smoothingTime_s);
        const T flowCapacity_J_m3K = p.oil.density_kg_m3 * p.oil.specificHeat_J_kgK;
        // Exact relaxation of a part toward oil temperature + friction power / (flow capacity + bath conductance);
        // the oil receives the friction heat the part did not store.
        const auto heatPart = [&](Feed& feed, const PartThermalParameters<T>& thermal, T count) {
            const double capacity = double(thermal.heatCapacity_J_K) * double(count);
            const double conductance = double(feed.flow_m3_s) * double(flowCapacity_J_m3K)
                                       + double(thermal.bathConductance_W_K) * double(count);
            const double before = feed.temperature_K;
            if (conductance > 0) {
                const double target = oilTemperature_K + double(feed.power_W) / conductance;
                feed.temperature_K = target + (before - target) * std::exp(-double(dt) * conductance / capacity);
            } else {
                feed.temperature_K += double(dt) * double(feed.power_W) / capacity;
            }
            feed.temperature_K = std::max(feed.temperature_K, 1.0);
            oilHeat_W += T(double(feed.power_W) - capacity * (feed.temperature_K - before) / double(dt));
        };
        for (auto& c : cylinders) {
            updateFilm(c.feed);
            if (p.rodBearing) {
                updateFilm(c.rod);
                heatPart(c.rod, p.rodBearing->thermal, T(1));
            }
            c.chamber->addWallHeat_J((p.piston.linerHeatShare * c.power_W - c.jetCooling_W) * dt);
            c.meanCoefficient += smoothing * (c.coefficient - c.meanCoefficient);
            c.meanPower_W += smoothing * (c.power_W - c.meanPower_W);
        }
        if (p.mainBearings) {
            updateFilm(mains);
            heatPart(mains, p.mainBearings->thermal, p.mainBearings->count);
        }
        for (auto& valve : valveFeeds) {
            updateFilm(valve.feed);
            heatPart(valve.feed, p.valveTrain->thermal, T(1));
        }
        if (p.propellerBearing && driveshaft) {
            updateFilm(propellerFeed);
            heatPart(propellerFeed, p.propellerBearing->thermal, T(1));
        }
        if (p.reductionGear && transmission && driveshaft) {
            updateFilm(gearFeed);
            heatPart(gearFeed, p.reductionGear->thermal, T(1));
        }
        // Exact relaxation toward the cooler and ambient temperatures plus the steady rise of the heat input.
        // The cover gasket lifts above the regulated pressure. Only the
        // surplus can escape; high shear creates mist even before oil smokes.
        const double limit = 1.30 * reliefPressure_Pa();
        const double mist = 0.025 + 0.12 * std::clamp(coverPressure_Pa / limit - 1, 0.0, 1.0)
                            + 0.55 * p.oil.degradation(T(oilTemperature_K));
        inventory.discharge(dt, coverPressure_Pa, limit, p.oil.density_kg_m3, 5e-6, mist, bypass_kg_s);
        const double heatCapacity = std::max(0.01 * p.oilMass_kg, inventory.remaining_kg) * p.oil.specificHeat_J_kgK;
        const double before = oilTemperature_K;
        const double cooler = coolerConnected
            ? coolerWet * (networkSupply ? std::min(double(p.coolerConductance_W_K),
                                        double(p.oil.density_kg_m3) * double(p.oil.specificHeat_J_kgK)
                                            * networkSupply->coolerFlow_m3_s)
                             : double(p.coolerConductance_W_K) * inventory.pickup())
            : 0.0;
        const double conductance = cooler + double(p.crankcaseConductance_W_K);
        if (conductance > 0) {
            const double target = (cooler * coolerTemperature_K
                                   + double(p.crankcaseConductance_W_K) * double(p.ambientTemperature_K)
                                   + double(oilHeat_W)) / conductance;
            oilTemperature_K = target + (oilTemperature_K - target) * std::exp(-double(dt) * conductance / heatCapacity);
        } else {
            oilTemperature_K += double(dt) * double(oilHeat_W) / heatCapacity;
        }
        oilTemperature_K = std::max(oilTemperature_K, 1.0);
        const T coolerHeat_J = T(cooler
                                 * (0.5 * (before + oilTemperature_K) - coolerTemperature_K) * double(dt));
        coolerHeatPending_J += coolerHeat_J;
        meanCoolerHeat_W += smoothing * (coolerHeat_J / dt - meanCoolerHeat_W);
        meanFrictionPower_W += smoothing * (frictionPowerNow_W - meanFrictionPower_W);
    }

    LubricationState<T> getState() const {
        const auto partTemperature = [&](bool present, const Feed& feed) {
            return T(present ? feed.temperature_K : oilTemperature_K);
        };
        const T oil = T(oilTemperature_K);
        LubricationState<T> state{oil, pressure_Pa / T(1000), flowPerShare_m3_s * totalShare,
                                  p.oil.viscosity_Pas(oil), meanFrictionPower_W, meanCoolerHeat_W,
                                  partTemperature(bool(p.mainBearings), mains), oil, oil,
                                  partTemperature(p.reductionGear && transmission && driveshaft, gearFeed),
                                  partTemperature(p.propellerBearing && driveshaft, propellerFeed), {}, inventory};
        for (const auto& c : cylinders) {
            const T rod = partTemperature(bool(p.rodBearing), c.rod);
            state.hottestRodBearingTemperature_K = std::max(state.hottestRodBearingTemperature_K, rod);
            state.cylinders.push_back({c.meanCoefficient, c.meanPower_W, c.chamber->getWallTemperature_Kelvin(),
                                       c.clearance_m, c.feed.film, c.degradation, rod});
        }
        for (const auto& valve : valveFeeds) {
            state.hottestValveTemperature_K = std::max(state.hottestValveTemperature_K, T(valve.feed.temperature_K));
        }
        return state;
    }

    T getOilTemperature_K() const { return T(oilTemperature_K); }
    // Soaks the oil and every lubricated part at this temperature (e.g. a pre-warmed engine).
    void setOilTemperature_K(T kelvin) {
        if (!(std::isfinite(kelvin) && kelvin > T(0))) {
            throw std::invalid_argument("Oil temperature must be positive and finite");
        }
        oilTemperature_K = kelvin;
        for (auto& c : cylinders) {
            c.rod.temperature_K = kelvin;
        }
        for (auto& valve : valveFeeds) {
            valve.feed.temperature_K = kelvin;
        }
        mains.temperature_K = propellerFeed.temperature_K = gearFeed.temperature_K = kelvin;
    }

    // The oil cooler's cold side, e.g. the coolant loop temperature.
    void setAmbient(T kelvin, T pressure) {
        p.ambientTemperature_K = kelvin;
        p.piston.crankcasePressure_kPa = pressure;
    }

    void setCoolerTemperature_K(T kelvin, T wet = T(1)) {
        coolerWet = wet;
        if (!(std::isfinite(kelvin) && kelvin > T(0))) {
            throw std::invalid_argument("Oil cooler temperature must be positive and finite");
        }
        coolerTemperature_K = kelvin;
    }

    // Whether the oil flows through its cooler (the layout's oil circuit, see fluid_circuit); off, it rejects no heat.
    void setCoolerConnected(bool connected) { coolerConnected = connected; }
    bool isCoolerConnected() const { return coolerConnected; }

    struct NetworkSupply {
        T pressure_Pa, galleryFlow_m3_s, coolerFlow_m3_s, pumpFlow_m3_s;
    };
    T mechanicalPumpFlow_m3_s() const {
        return engine_components::Pump::displacementFlow(p.pumpDisplacement_m3_per_rad, crankshaft->getSpeed_rad_s());
    }
    T auxiliaryPumpFlow_m3_s() const { return auxiliaryFlow_m3_s; }
    T pumpDelivery_m3_s() const {
        return (mechanicalPumpFlow_m3_s() + auxiliaryFlow_m3_s) * T(inventory.pickup());
    }
    T pumpHead_Pa() const { return reliefPressure_Pa() * T(inventory.pickup()); }
    const FluidInventory& fluid() const { return inventory; }
    void refill() {
        inventory.refill(oilTemperature_K, p.ambientTemperature_K, p.oil.specificHeat_J_kgK);
    }
    T oilViscosity_Pas() const { return p.oil.viscosity_Pas(T(oilTemperature_K)); }
    T oilDensity_kg_m3() const { return p.oil.density_kg_m3; }
    T galleryResistance_Pa_s_m3() const { return oilViscosity_Pas() / p.galleryConductance_m3; }
    T reliefPressure_Pa() const { return p.reliefPressure_kPa * T(1000); }
    void setNetworkSupply(std::optional<NetworkSupply> supply) { networkSupply = supply; }

    // Heat the oil has given to the cooler since the last call (negative if the cooler warmed it), then resets.
    T takeCoolerHeat_J() { return std::exchange(coolerHeatPending_J, T(0)); }

    // Instantaneous total friction power of the lubricated parts (W).
    T getFrictionPower_W() const { return frictionPowerNow_W; }

private:
    struct Feed {
        T share;
        T film;
        T flow_m3_s = T(0);
        double temperature_K = Constants::roomTemperature_Kelvin;  // double: per-step changes are below float resolution
        T power_W = T(0);    // friction heating the part in this step
    };

    struct PistonState {
        CrankshaftConnection<T>* link;
        Cylinder<T>* cylinder;
        PipeComponent<T>* chamber;
        Feed feed;
        Feed rod{T(0), T(1)};
        T boreDiameter_m = T(0);
        T clearance_m = T(0);
        T degradation = T(0);
        T coefficient = T(0);
        T power_W = T(0);
        T jetCooling_W = T(0);
        T meanCoefficient = T(0);
        T meanPower_W = T(0);
    };

    struct ValveFeed {
        ValveConnection<T>* valve;
        Feed feed;
    };

    bool coolerConnected = true;
    std::optional<NetworkSupply> networkSupply;

    static constexpr T referenceTemperature_K = T(293.15);
    static constexpr T pistonStictionSpeed_m_s = T(0.02);
    static constexpr T shaftStictionSpeed_rad_s = T(0.5);
    static constexpr T smoothingTime_s = T(0.2);

    static T smoothSign(T value, T scale) { return value / std::sqrt(value * value + scale * scale); }

    // Stribeck boundary share: oiled or dry contact by the film left, fading as the duty number builds a film.
    T boundaryCoefficient(T duty, T transition, T film, T degradation) const {
        const T availability = film * (T(1) - degradation);
        const T coefficient = p.boundary.dry + (p.boundary.oiled - p.boundary.dry) * availability;
        return coefficient * std::exp(-duty * availability / transition);
    }

    // Friction torque magnitude-with-sign of a journal bearing set at the film temperature of its feed; records
    // the friction power that heats the bearings.
    T journalTorque(const JournalBearingParameters<T>& b, T loadPerBearing_N, T omega, Feed& feed) {
        const T viscosity = p.oil.viscosity_Pas(T(feed.temperature_K));
        const T degradation = p.oil.degradation(T(feed.temperature_K));
        const T film = feed.film;
        const T load = std::max(loadPerBearing_N, T(1));
        const T unitLoad_Pa = load / (T(2) * b.radius_m * b.length_m);
        const T ratio = b.radius_m / b.clearance_m;
        const T sommerfeld = ratio * ratio * viscosity * std::abs(omega) / (T(2) * std::numbers::pi_v<T> * unitLoad_Pa);
        const T boundary = boundaryCoefficient(sommerfeld, b.transition, film, degradation) * load * b.radius_m;
        const T petroff = T(2) * std::numbers::pi_v<T> * viscosity * std::abs(omega) * b.radius_m * b.radius_m
                          * b.radius_m * b.length_m / b.clearance_m * film * (T(1) - degradation);
        const T torque = b.count * (boundary * smoothSign(omega, shaftStictionSpeed_rad_s)
                                    + petroff * (omega < T(0) ? T(-1) : T(1)));
        feed.power_W = torque * omega;
        frictionPowerNow_W += feed.power_W;
        return torque;
    }

    static bool validThermal(const PartThermalParameters<T>& thermal) {
        return std::isfinite(thermal.heatCapacity_J_K) && thermal.heatCapacity_J_K > T(0)
               && std::isfinite(thermal.bathConductance_W_K) && thermal.bathConductance_W_K >= T(0);
    }

    void validate() const {
        p.oil.validate();
        const auto positive = [](T value) { return std::isfinite(value) && value > T(0); };
        const auto& q = p.piston;
        if (!positive(p.oilMass_kg) || !positive(p.initialTemperature_K) || !positive(p.pumpDisplacement_m3_per_rad)
            || !positive(p.galleryConductance_m3) || !positive(p.reliefPressure_kPa)
            || !(p.coolerConductance_W_K >= T(0)) || !positive(p.coolerTemperature_K)
            || !(p.crankcaseConductance_W_K >= T(0)) || !positive(p.ambientTemperature_K)
            || !positive(p.supplyMargin) || !positive(p.filmBuildUp_rad)
            || !(p.residualFilm >= T(0) && p.residualFilm <= T(1)) || !positive(p.drainTime_s)
            || !(p.boundary.oiled > T(0) && p.boundary.dry >= p.boundary.oiled)
            || !positive(q.ringTension_N) || !(q.ringHeight_m >= T(0)) || !positive(q.ringCount)
            || !(q.ringHydrodynamic >= T(0)) || !positive(q.ringTransition) || !(q.skirtArea_m2 >= T(0))
            || !positive(q.contactClearance_m) || !(q.skirtStiffness_N_m >= T(0)) || !(q.oilShare >= T(0))
            || !(q.linerHeatShare >= T(0) && q.linerHeatShare <= T(1))
            || !(q.jetCoolingEffectiveness >= T(0) && q.jetCoolingEffectiveness <= T(1))) {
            throw std::invalid_argument("Invalid oil system parameters");
        }
        for (const auto* b : {p.mainBearings ? &*p.mainBearings : nullptr, p.rodBearing ? &*p.rodBearing : nullptr}) {
            if (b && (!positive(b->radius_m) || !positive(b->length_m) || !positive(b->clearance_m)
                      || !positive(b->count) || !(b->oilShare >= T(0)) || !positive(b->transition)
                      || !validThermal(b->thermal))) {
                throw std::invalid_argument("Invalid journal bearing parameters");
            }
        }
        if (p.valveTrain && (!(p.valveTrain->springPreload_N > T(0)) || !(p.valveTrain->springRate_N_m >= T(0))
                             || !positive(p.valveTrain->camBaseRadius_m) || !positive(p.valveTrain->followerWidth_m)
                             || !positive(p.valveTrain->transition) || !(p.valveTrain->oilShare >= T(0))
                             || !validThermal(p.valveTrain->thermal))) {
            throw std::invalid_argument("Invalid valve train parameters");
        }
        if (p.propellerBearing && (!positive(p.propellerBearing->pitchDiameter_m)
                                   || !(p.propellerBearing->viscousFactor >= T(0))
                                   || !(p.propellerBearing->loadFactor >= T(0)) || !(p.propellerBearing->oilShare >= T(0))
                                   || !validThermal(p.propellerBearing->thermal))) {
            throw std::invalid_argument("Invalid propeller bearing parameters");
        }
        if (p.reductionGear && (!positive(p.reductionGear->pinionPitchRadius_m) || !positive(p.reductionGear->faceWidth_m)
                                || !(p.reductionGear->slidingRatio >= T(0)) || !positive(p.reductionGear->transition)
                                || !(p.reductionGear->oilShare >= T(0)) || !validThermal(p.reductionGear->thermal))) {
            throw std::invalid_argument("Invalid reduction gear parameters");
        }
    }

    OilSystemParameters<T> p;
    FluidInventory inventory{double(p.oilMass_kg)};
    double bypass_kg_s{}, coverPressure_Pa{};
    T coolerWet = T(1);
    Crankshaft<T>* crankshaft;
    Driveshaft<T>* driveshaft;
    Transmission<T>* transmission;
    std::vector<PistonState> cylinders;
    std::vector<ValveFeed> valveFeeds;
    Feed mains{T(0), T(1)};
    Feed propellerFeed{T(0), T(1)};
    Feed gearFeed{T(0), T(1)};
    T totalShare = T(1);
    double coolerTemperature_K;
    double oilTemperature_K;  // double: per-step changes are below float resolution
    T pressure_Pa = T(0);
    T flowPerShare_m3_s = T(0);
    T auxiliaryFlow_m3_s = T(0);
    T frictionPowerNow_W = T(0);
    T meanFrictionPower_W = T(0);
    T oilHeat_W = T(0);
    T coolerHeatPending_J = T(0);
    T meanCoolerHeat_W = T(0);
    T stepSpeed_rad_s = T(0);
};

} // namespace SimulatorSandbox
