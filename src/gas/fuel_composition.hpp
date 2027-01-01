#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include "common/constants.hpp"

namespace SimulatorSandbox {

template<class T>
class GasConnection;

// Single-zone direct injection. The transported fractions and their sensible
// heat/latent energy remain common to all pipes; reaction kinetics do not.
template<class T>
struct DieselParameters {
    T cetane, advance_rad, duration_rad, fullDose_kg, idle_rpm, rated_rpm, cutoff_rpm;
    T minimumAirFuelRatio, sprayTime_s, burnTime_s, hotWallRate_per_s;

    void validate() const {
        if (!(cetane >= 20 && cetane <= 100 && advance_rad >= 0 && advance_rad < 1 &&
              duration_rad > 0 && duration_rad < 2 && fullDose_kg > 0 && fullDose_kg < 1 &&
              idle_rpm > 0 && rated_rpm > idle_rpm && cutoff_rpm > rated_rpm &&
              minimumAirFuelRatio >= 14.5 && sprayTime_s > 0 && burnTime_s > 0 && hotWallRate_per_s >= 0))
            throw std::invalid_argument("Invalid diesel fuel, injection timing or governor");
    }
};

template<class T>
struct FuelComposition {
    static_assert(std::is_floating_point_v<T>, "Thermodynamics requires a floating-point type");

public:
    unsigned int octaneRating = 95;
    T liquidFuelFraction = T(0);
    T vaporisedFuelFraction = T(0);
    T gasFuelFraction = T(0);
    T exhaustGasFraction = T(0);
    T liquidFuelTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T vaporisedFuelTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T gasFuelTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T exhaustGasTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T oxygenFraction = T(0);
    T inertGasFraction = T(0);
    T oxidizerTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T autoignitionIntegral = T(0);
    bool flameIgnited = false;
    T mass_kg = T(0);
    T getPressure_kPa(T volume_m3) const {
        if (!std::isfinite(volume_m3) || volume_m3 <= T(0)) {
            throw std::invalid_argument("Available volume must be positive and finite");
        }
        validateParcel();
        const auto& p = properties();
        const auto fractions = massFractions();
        const auto kelvin = temperatures();
        T pressure = T(0);
        for (std::size_t i = 1; i < fractions.size(); ++i) {
            pressure += fractions[i] * p.gasConstants[i] * kelvin[i];
        }
        pressure *= mass_kg / volume_m3 / T(1000);
        if (!std::isfinite(pressure) || pressure < T(0)) {
            throw std::runtime_error("Parcel pressure is not representable");
        }
        return pressure;
    }

    T getInternalEnergy_J() const {
        validateParcel();
        const auto& p = properties();
        const auto fractions = massFractions();
        const auto kelvin = temperatures();
        T energy = (fractions[1] + fractions[2]) * p.latentHeat;
        for (std::size_t i = 0; i < fractions.size(); ++i) {
            energy += fractions[i] * (p.cp[i] * (kelvin[i] - T(Constants::roomTemperature_Kelvin))
                                      - p.gasConstants[i] * kelvin[i]);
        }
        energy *= mass_kg;
        if (!std::isfinite(energy)) {
            throw std::runtime_error("Parcel internal energy is not representable");
        }
        return energy;
    }

    T getTemperature_Kelvin() const {
        validateComposition();
        const auto& p = properties();
        const auto fractions = massFractions();
        const auto kelvin = temperatures();
        T capacity = T(0);
        T energy = T(0);
        for (std::size_t i = 0; i < fractions.size(); ++i) {
            const T cv = fractions[i] * (p.cp[i] - p.gasConstants[i]);
            capacity += cv;
            energy += cv * kelvin[i];
        }
        if (capacity == T(0)) {
            return T(Constants::roomTemperature_Kelvin);
        }
        const T result = energy / capacity;
        if (!std::isfinite(result) || result <= T(0)) {
            throw std::runtime_error("Parcel temperature is not representable");
        }
        return result;
    }

    // Advances wall heat transfer, phase change and combustion in a rigid volume.
    // Returns the absolute pressure at the end of the step in kPa. The heat the gas received from the wall
    // during the step (negative when the gas heats the wall) is stored in heatFromWall_J when it is given.
    // A positive wall heat capacity couples the wall temperature into the integration: gas and wall relax
    // together towards their common temperature, so the wall gains exactly the heat the gas loses and neither
    // overshoots. Zero treats the wall as an ideal reservoir at a fixed temperature.
    T evolve(T deltaTime, T wallTemperature_Kelvin, T volume_m3, bool spark = false,
             T heatTransferRate_per_s = T(10), T* heatFromWall_J = nullptr, T wallHeatCapacity_J_K = T(0),
             T* fuelBurned_kg = nullptr, const DieselParameters<T>* diesel = nullptr) {
        if (!std::isfinite(deltaTime) || deltaTime < T(0) || deltaTime > T(10)
            || !std::isfinite(wallTemperature_Kelvin) || wallTemperature_Kelvin <= T(0)
            || !std::isfinite(heatTransferRate_per_s) || heatTransferRate_per_s < T(0)
            || !std::isfinite(wallHeatCapacity_J_K) || wallHeatCapacity_J_K < T(0)
            || !std::isfinite(autoignitionIntegral) || autoignitionIntegral < T(0)
            || autoignitionIntegral > T(1)) {
            throw std::invalid_argument("Invalid thermodynamic timestep, environment or ignition state");
        }
        if (!std::isfinite(volume_m3) || volume_m3 <= T(0)) {
            throw std::invalid_argument("Available volume must be positive and finite");
        }
        validateParcel();
        if (heatFromWall_J) {
            *heatFromWall_J = T(0);
        }
        if (fuelBurned_kg) {
            *fuelBurned_kg = T(0);
        }
        if (deltaTime == T(0) || mass_kg == T(0)) {
            return getPressure_kPa(volume_m3);
        }
        return integrate(deltaTime, wallTemperature_Kelvin, volume_m3, spark, heatTransferRate_per_s,
                         heatFromWall_J, wallHeatCapacity_J_K, fuelBurned_kg, diesel);
    }

    // Instantaneous reversible adiabatic compression or expansion of the gas.
    // Returns the absolute pressure at the new volume in kPa.
    T changeVolume_m3(T volume_m3, T newVolume_m3) {
        getPressure_kPa(volume_m3);
        if (!std::isfinite(newVolume_m3) || newVolume_m3 <= T(0)) {
            throw std::invalid_argument("Available volume must be positive and finite");
        }
        if (mass_kg == T(0) || newVolume_m3 == volume_m3) {
            return getPressure_kPa(newVolume_m3);
        }
        const auto& p = properties();
        const auto fractions = massFractions();
        T capacity = T(0);
        T gasConstant = T(0);
        for (std::size_t i = 0; i < fractions.size(); ++i) {
            capacity += fractions[i] * (p.cp[i] - p.gasConstants[i]);
            gasConstant += fractions[i] * p.gasConstants[i];
        }
        const T kelvin = getTemperature_Kelvin()
            * std::exp(-gasConstant / capacity * (std::log(newVolume_m3) - std::log(volume_m3)));
        if (!std::isfinite(kelvin) || kelvin <= T(0)) {
            throw std::runtime_error("Volume change produced an unrepresentable state");
        }
        auto result = *this;
        result.setTemperature(kelvin);
        const T pressure = result.getPressure_kPa(newVolume_m3);
        *this = result;
        return pressure;
    }

    /*
        Adds liquid fuel droplets (e.g. sprayed by a carburettor jet) at the given temperature. The mixture's
        internal energy grows by exactly the droplets' sensible energy and the parcel settles at a common
        temperature; the liquid only evaporates during evolve. A parcel holding fuel or combustion products
        must have the same PRF octane rating; a parcel without them takes the rating of the injected fuel.
    */
    void addLiquidFuel(T fuelMass_kg, T fuelTemperature_Kelvin, unsigned int fuelOctaneRating) {
        if (!std::isfinite(fuelMass_kg) || fuelMass_kg < T(0) || !std::isfinite(fuelTemperature_Kelvin)
            || fuelTemperature_Kelvin <= T(0) || fuelOctaneRating > 100) {
            throw std::invalid_argument("Injected fuel needs a nonnegative mass, a physical temperature and an octane rating up to 100");
        }
        validateParcel();
        if (fuelMass_kg == T(0)) {
            return;
        }
        auto fractions = massFractions();
        auto result = *this;
        if (fuelOctaneRating != octaneRating) {
            if (fractions[0] + fractions[1] + fractions[2] + fractions[3] > T(0)) {
                throw std::invalid_argument("Injected fuel requires the same PRF octane rating as the parcel");
            }
            // Without fuel or products the energy does not depend on the rating.
            result.octaneRating = fuelOctaneRating;
        }
        const auto& p = result.properties();
        const T referenceTemperature = T(Constants::roomTemperature_Kelvin);
        const T energy = result.getInternalEnergy_J()
                         + fuelMass_kg * p.cp[0] * (fuelTemperature_Kelvin - referenceTemperature);
        const T originalMass = mass_kg;
        const T newMass = originalMass + fuelMass_kg;
        if (!std::isfinite(newMass)) {
            throw std::invalid_argument("Resulting parcel mass is not representable");
        }
        T sum = T(0);
        for (std::size_t i = 0; i < fractions.size(); ++i) {
            fractions[i] = (fractions[i] * originalMass + (i == 0 ? fuelMass_kg : T(0))) / newMass;
            sum += fractions[i];
        }
        T capacity = T(0);
        T enthalpyOffset = T(0);
        for (std::size_t i = 0; i < fractions.size(); ++i) {
            fractions[i] /= sum;
            capacity += fractions[i] * (p.cp[i] - p.gasConstants[i]);
            enthalpyOffset += fractions[i] * p.cp[i];
        }
        // Inverts getInternalEnergy_J for a common temperature of every phase.
        const T kelvin = (energy / newMass + enthalpyOffset * referenceTemperature
                          - (fractions[1] + fractions[2]) * p.latentHeat) / capacity;
        result.mass_kg = newMass;
        result.setMassFractions(fractions);
        result.setTemperature(kelvin);
        result.validateParcel();
        *this = result;
    }

    // Preserve species fractions; normalize mass using the gas solver's
    // own equation of state rather than a second rounded gas constant.
    void equilibrate(T kelvin, T pressure_kPa, T volume_m3) {
        setTemperature(kelvin);
        mass_kg *= pressure_kPa / getPressure_kPa(volume_m3);
    }

    static FuelComposition<T> createEnvironmentAir(T kelvin, T volume_m3) {
        FuelComposition<T> environment;
        environment.mass_kg = volume_m3 * T(1.225); // approximate density of air at room temperature in kg/m^3
        environment.oxygenFraction = T(0.23);
        environment.inertGasFraction = T(0.77);
        environment.setTemperature(kelvin);
        return environment;
    }

private:
    friend class GasConnection<T>;

    T transferGasMass(T transferredMass_kg, const FuelComposition& sourceVolume,
                      T incomingEnergy_J) {
        validateParcel();
        if (!std::isfinite(transferredMass_kg)) {
            throw std::invalid_argument("Transferred gas mass must be finite");
        }
        if (transferredMass_kg == T(0)) {
            return T(0);
        }
        const auto& p = properties();
        auto fractions = massFractions();
        T flowEnergy;
        // Rounding must not accumulate across many explicit exchange steps.
        const auto normalize = [&fractions] {
            T sum = T(0);
            for (const T fraction : fractions) {
                sum += fraction;
            }
            for (T& fraction : fractions) {
                fraction /= sum;
            }
        };
        if (transferredMass_kg > T(0)) {
            const T initialEnergy = getInternalEnergy_J();
            sourceVolume.validateComposition();
            const auto source = sourceVolume.massFractions();
            if (sourceVolume.octaneRating != octaneRating
                && (source[1] + source[2] + source[3]) > T(0)) {
                throw std::invalid_argument("Fuel/product gas exchange requires the same PRF octane rating");
            }
            T sourceGas = T(0);
            for (std::size_t i = 1; i < source.size(); ++i) {
                sourceGas += source[i];
            }
            if (sourceGas == T(0)) {
                throw std::invalid_argument("An incoming source volume must contain gas");
            }
            const T originalMass = mass_kg;
            this->mass_kg += transferredMass_kg;
            if (!std::isfinite(this->mass_kg)) {
                throw std::invalid_argument("Resulting parcel mass is not representable");
            }
            fractions[0] *= originalMass / this->mass_kg;
            for (std::size_t i = 1; i < fractions.size(); ++i) {
                fractions[i] = (originalMass * fractions[i] + transferredMass_kg * source[i] / sourceGas)
                              / this->mass_kg;
            }
            flowEnergy = incomingEnergy_J;
            normalize();
            this->setMassFractions(fractions);
            T cpTotal = T(0);
            T cvTotal = T(0);
            for (std::size_t i = 0; i < fractions.size(); ++i) {
                cpTotal += this->mass_kg * fractions[i] * p.cp[i];
                cvTotal += this->mass_kg * fractions[i] * (p.cp[i] - p.gasConstants[i]);
            }
            const T latent = this->mass_kg * (fractions[1] + fractions[2]) * p.latentHeat;
            this->setTemperature((initialEnergy + flowEnergy + cpTotal * T(Constants::roomTemperature_Kelvin) - latent) / cvTotal);
            this->autoignitionIntegral = T(0);
        } else {
            T gasFraction = T(0);
            T gasConstant = T(0);
            T gasCapacity = T(0);
            T oldCapacity = T(0);
            for (std::size_t i = 0; i < fractions.size(); ++i) {
                oldCapacity += mass_kg * fractions[i] * (p.cp[i] - p.gasConstants[i]);
                if (i != 0) {
                    gasFraction += fractions[i];
                    gasConstant += fractions[i] * p.gasConstants[i];
                    gasCapacity += fractions[i] * (p.cp[i] - p.gasConstants[i]);
                }
            }
            const T removed = -transferredMass_kg;
            if (gasFraction == T(0) || removed > mass_kg * gasFraction) {
                throw std::invalid_argument("Cannot remove more gas than the parcel contains");
            }
            const T originalMass = mass_kg;
            const T initialTemperature = getTemperature_Kelvin();
            T gasInternalEnergy_per_kg = T(0);
            for (std::size_t i = 1; i < fractions.size(); ++i) {
                gasInternalEnergy_per_kg += fractions[i]
                    * ((p.cp[i] - p.gasConstants[i]) * initialTemperature
                       - p.cp[i] * T(Constants::roomTemperature_Kelvin)
                       + (i <= 2 ? p.latentHeat : T(0)));
            }
            gasInternalEnergy_per_kg /= gasFraction;
            // Only a fully drained parcel needs its total energy; partial outflows use the per-kg energy.
            const T initialEnergy = removed == mass_kg ? getInternalEnergy_J() : T(0);
            this->mass_kg -= removed;
            if (this->mass_kg == T(0)) {
                fractions.fill(T(0));
                this->setMassFractions(fractions);
                this->setTemperature(T(Constants::roomTemperature_Kelvin));
                flowEnergy = -initialEnergy;
            } else {
                fractions[0] *= originalMass / this->mass_kg;
                for (std::size_t i = 1; i < fractions.size(); ++i) {
                    fractions[i] = std::max(T(0), originalMass * fractions[i]
                                           - removed * fractions[i] / gasFraction) / this->mass_kg;
                }
                normalize();
                this->setMassFractions(fractions);
                const T removedCapacity = removed * gasCapacity / gasFraction;
                const T newCapacity = oldCapacity - removedCapacity;
                const T logTemperatureRatio = gasConstant / gasCapacity
                    * std::log1p(-removedCapacity / oldCapacity);
                this->setTemperature(initialTemperature * std::exp(logTemperatureRatio));
                // Avoid subtracting the nearly equal total energies of a large reservoir for a tiny outflow.
                flowEnergy = -removed * gasInternalEnergy_per_kg
                    + newCapacity * initialTemperature * std::expm1(logTemperatureRatio);
            }
        }
        if ((this->vaporisedFuelFraction + this->gasFuelFraction) == T(0) || this->oxygenFraction == T(0)) {
            this->flameIgnited = false;
            this->autoignitionIntegral = T(0);
        }
        validateParcel();
        if (!std::isfinite(flowEnergy)) {
            throw std::runtime_error("Gas exchange energy is not representable");
        }
        return flowEnergy;
    }

    T integrate(T deltaTime, T ambientTemperature_Kelvin, T volume_m3, bool spark,
                T heatTransferRate_per_s, T* heatFromWall_J, T wallHeatCapacity_J_K, T* fuelBurned_kg,
                const DieselParameters<T>* diesel) {
        auto mass = massFractions();
        const auto kelvinByPhase = temperatures();
        const auto steps = static_cast<unsigned int>(std::ceil(deltaTime / T(0.0001)));
        const T dt = deltaTime / T(steps);
        const auto& p = properties();
        const auto& cp = p.cp;
        const auto& gasConstants = p.gasConstants;
        const T isoMole = p.isoMole;
        const T oxygenPerFuel = diesel ? T(14.5 * .23) : p.oxygenPerFuel;
        const T latentHeat = p.latentHeat;
        const T heatingValue = diesel ? T(42.6e6) : p.heatingValue;
        const T referenceTemperature = T(Constants::roomTemperature_Kelvin);
        T energy = (mass[1] + mass[2]) * latentHeat;
        for (std::size_t i = 0; i < mass.size(); ++i) {
            energy += mass[i] * (cp[i] * (kelvinByPhase[i] - referenceTemperature)
                                - gasConstants[i] * kelvinByPhase[i]);
        }
        const auto gasConstant = [&]() {
            T result = T(0);
            for (std::size_t i = 1; i < mass.size(); ++i) {
                result += mass[i] * gasConstants[i];
            }
            return result;
        };
        const auto heatCapacity = [&]() {
            T result = T(0);
            for (std::size_t i = 0; i < mass.size(); ++i) {
                result += mass[i] * (cp[i] - gasConstants[i]);
            }
            return result;
        };
        const auto temperature = [&]() {
            return referenceTemperature
                   + (energy - (mass[1] + mass[2]) * latentHeat
                      + gasConstant() * referenceTemperature) / heatCapacity();
        };
        const auto pressure = [&](T kelvin) {
            return mass_kg * gasConstant() * kelvin / volume_m3 / T(1000);
        };
        const auto saturationPressure = [&](T kelvin) {
            if (kelvin <= T(0)) {
                return T(0);
            }
            // Clausius-Clapeyron anchored at the normal boiling points (kPa).
            const T heptane = T(101.325) * std::exp(T(31770) / T(8.314462618)
                                                * (T(1) / T(371.58) - T(1) / kelvin));
            const T iso = T(101.325) * std::exp(T(30790) / T(8.314462618)
                                            * (T(1) / T(372.39) - T(1) / kelvin));
            return isoMole * iso + (T(1) - isoMole) * heptane;
        };
        T induction = autoignitionIntegral;
        bool burning = flameIgnited;
        T kelvin = temperature();
        T wallHeat_J = T(0);
        T wallKelvin = ambientTemperature_Kelvin;
        T fuelBurnedFraction = T(0);
        for (unsigned int step = 0; step < steps; ++step) {
            const T capacity = heatCapacity();
            // Hot, dense combustion gas increases head/liner heat flux.
            // Unlike a fixed efficiency loss this transfers energy to the
            // jacket and leaves less time for heat rejection at high rpm.
            T rate = heatTransferRate_per_s;
            if (diesel && kelvin > T(1000)) {
                const T hot = std::min(T(1), (kelvin - T(1000)) / T(500));
                rate += diesel->hotWallRate_per_s * hot * std::min(T(1), pressure(kelvin) / T(5000));
            }
            T stepWallHeat_J;
            if (wallHeatCapacity_J_K > T(0)) {
                // Exact two-body relaxation: the temperature difference decays at rate*(1 + Cgas/Cwall).
                const T gasCapacity_J_K = capacity * mass_kg;
                const T equilibrium = (gasCapacity_J_K * kelvin + wallHeatCapacity_J_K * wallKelvin)
                                      / (gasCapacity_J_K + wallHeatCapacity_J_K);
                const T relaxation = -std::expm1(-dt * rate
                                                 * (T(1) + gasCapacity_J_K / wallHeatCapacity_J_K));
                stepWallHeat_J = gasCapacity_J_K * (equilibrium - kelvin) * relaxation;
                wallKelvin -= stepWallHeat_J / wallHeatCapacity_J_K;
            } else {
                stepWallHeat_J = capacity * mass_kg * (ambientTemperature_Kelvin - kelvin)
                                 * -std::expm1(-dt * rate);
            }
            energy += stepWallHeat_J / mass_kg;
            wallHeat_J += stepWallHeat_J;

            const T condensable = mass[0] + mass[1];
            if (diesel) {
                // Atomized spray evaporates rapidly in hot compressed air.
                const T hot = std::clamp((temperature() - T(400)) / T(300), T(0), T(1));
                const T vapor = mass[0] * -std::expm1(-dt * hot / diesel->sprayTime_s);
                mass[0] -= vapor;
                mass[1] += vapor;
            } else if (condensable > T(0)) {
                const auto phaseResidual = [&](T vapor) {
                    const T candidateCapacity = capacity + (vapor - mass[1])
                        * (cp[1] - cp[0] - gasConstants[1]);
                    const T candidateGasConstant = gasConstant() + (vapor - mass[1]) * gasConstants[1];
                    const T candidateTemperature = referenceTemperature
                        + (energy - (vapor + mass[2]) * latentHeat
                           + candidateGasConstant * referenceTemperature)
                          / candidateCapacity;
                    if (candidateTemperature <= T(0)) {
                        return std::numeric_limits<T>::max();
                    }
                    const T partialPressure
                        = mass_kg * vapor * gasConstants[1] * candidateTemperature / volume_m3 / T(1000);
                    return partialPressure - saturationPressure(candidateTemperature);
                };
                T equilibriumVapor;
                if (phaseResidual(T(0)) >= T(0)) {
                    equilibriumVapor = T(0);
                } else if (phaseResidual(condensable) <= T(0)) {
                    equilibriumVapor = condensable;
                } else {
                    T low = T(0);
                    T high = condensable;
                    for (int iteration = 0; iteration < std::numeric_limits<T>::digits; ++iteration) {
                        const T middle = (low + high) / T(2);
                        if (phaseResidual(middle) > T(0)) {
                            high = middle;
                        } else {
                            low = middle;
                        }
                    }
                    equilibriumVapor = (low + high) / T(2);
                }
                mass[1] += (equilibriumVapor - mass[1]) * -std::expm1(-dt / T(0.01));
                mass[0] = condensable - mass[1];
            }
            kelvin = temperature();
            const T combustible = mass[1] + mass[2];
            if (combustible > T(0) && mass[4] > T(0) && (!diesel || pressure(kelvin) > T(400))) {
                burning = burning || (!diesel && spark) || induction == T(1);
                T burnTime = burning ? dt : T(0);
                if (!burning && kelvin >= T(650)) {
                    // Douaud-Eyzat delay, seconds and atmospheres (octane term precomputed in properties()).
                    // Diesel Arrhenius approximation: 1 ms at 800 K, 30 bar, CN 50.
                    const T logDelay = diesel
                        ? std::log(T(.001) * T(50) / diesel->cetane * T(3000) / pressure(kelvin))
                            + T(4800) * (T(1) / kelvin - T(1) / T(800))
                        : p.logIgnitionDelayScale
                        - T(1.7) * std::log(pressure(kelvin) / T(101.325))
                        + T(3800) / kelvin;
                    const T delay = std::exp(logDelay);
                    const T timeToIgnition = (T(1) - induction) * delay;
                    if (timeToIgnition <= dt) {
                        induction = T(1);
                        burning = true;
                        burnTime = dt - timeToIgnition;
                    } else {
                        induction += dt / delay;
                    }
                }
                if (burning) {
                    const T tau = diesel ? diesel->burnTime_s : T(.002);
                    const T burned = std::min(combustible * -std::expm1(-burnTime / tau),
                                              mass[4] / oxygenPerFuel);
                    fuelBurnedFraction += burned;
                    const T vaporBurned = burned * (mass[1] / combustible);
                    const T gasBurned = burned - vaporBurned;
                    mass[1] = std::max(T(0), mass[1] - vaporBurned);
                    mass[2] = std::max(T(0), mass[2] - gasBurned);
                    mass[4] = std::max(T(0), mass[4] - burned * oxygenPerFuel);
                    mass[3] += burned * (T(1) + oxygenPerFuel);
                    energy += burned * heatingValue;
                    // The flame goes out once the remaining mixture is below the lean flammability limit
                    // (equivalence ratio 0.5), or once the fuel that can still burn is diluted by the burnt gas
                    // to a twentieth of a stoichiometric charge's; otherwise residual gas would ignite every incoming
                    // fresh charge. Near stoichiometric, fuel and oxygen burn down together, and only the
                    // dilution limit ends the flame.
                    const T burnable = std::min(mass[1] + mass[2], mass[4] / oxygenPerFuel);
                    // A diffusion flame burns locally even with a very lean bulk charge.
                    if (mass[4] == T(0) || (diesel ? burnable < T(1e-8) :
                        (mass[1] + mass[2]) * oxygenPerFuel < T(0.5) * mass[4]
                        || burnable * oxygenPerFuel < T(0.05) * T(0.23))) {
                        burning = false;
                        induction = T(0);
                    }
                }
            } else {
                burning = false;
                induction = T(0);
            }
            kelvin = temperature();
            if (!std::isfinite(kelvin) || kelvin <= T(0)) {
                throw std::runtime_error("Thermodynamic integration produced an invalid temperature");
            }
        }
        auto result = *this;
        result.setMassFractions(mass);
        result.setTemperature(kelvin);
        result.autoignitionIntegral = induction;
        result.flameIgnited = burning;
        const T finalPressure = result.getPressure_kPa(volume_m3);
        *this = result;
        if (heatFromWall_J) {
            *heatFromWall_J = wallHeat_J;
        }
        if (fuelBurned_kg) {
            *fuelBurned_kg = mass_kg * fuelBurnedFraction;
        }
        return finalPressure;
    }

    struct Properties {
        std::array<T, 6> cp;
        std::array<T, 6> gasConstants;
        T molecularMass;
        T isoMole;
        T oxygenPerFuel;
        T productMolecularMass;
        T latentHeat;
        T heatingValue;
        T logIgnitionDelayScale;
    };

    // The properties only depend on the octane rating, so they are computed once per rating.
    const Properties& properties() const {
        if (octaneRating > 100) {
            throw std::invalid_argument("The PRF surrogate supports octane numbers from 0 to 100");
        }
        static const std::array<Properties, 101> table = [] {
            std::array<Properties, 101> result{};
            for (unsigned int rating = 0; rating < result.size(); ++rating) {
                result[rating] = computeProperties(rating);
            }
            return result;
        }();
        return table[octaneRating];
    }

    static Properties computeProperties(unsigned int octaneRating) {
        // Douaud-Eyzat delay, seconds and atmospheres. Below ON 50,
        // continue log(delay) with its ON-50 tangent, avoiding ON=0 singularity.
        const T octaneFactor = octaneRating >= 50
            ? std::pow(T(octaneRating) / T(100), T(3.402))
            : std::pow(T(0.5), T(3.402)) * std::exp(T(3.402) * (T(octaneRating) - T(50)) / T(50));
        const T isoVolume = T(octaneRating) / T(100);
        const T isoMass = isoVolume * T(692)
                         / (isoVolume * T(692) + (T(1) - isoVolume) * T(684));
        const T heptaneMass = T(1) - isoMass;
        const T fuelMoles = isoMass / T(114.2285) + heptaneMass / T(100.2019);
        const T oxygenPerFuel = T(31.998) * (T(12.5) * isoMass / T(114.2285)
                                           + T(11) * heptaneMass / T(100.2019));
        const T productMolecularMass = (T(1) + oxygenPerFuel)
            / (T(17) * isoMass / T(114.2285) + T(15) * heptaneMass / T(100.2019));
        return {{isoMass * T(2120) + heptaneMass * T(2240), T(1700), T(1700),
                 T(1300), T(918), T(1040)},
                {T(0), T(8314.462618) * fuelMoles, T(8314.462618) * fuelMoles,
                 T(8314.462618) / productMolecularMass, T(8314.462618) / T(31.998),
                 T(8314.462618) / T(28.0134)},
                T(1) / fuelMoles, (isoMass / T(114.2285)) / fuelMoles,
                oxygenPerFuel, productMolecularMass,
                isoMass * T(307000) + heptaneMass * T(365000),
                isoMass * T(44300000) + heptaneMass * T(44600000),
                std::log(T(0.01768) * octaneFactor)};
    }

    std::array<T, 6> massFractions() const {
        return {liquidFuelFraction, vaporisedFuelFraction, gasFuelFraction,
                exhaustGasFraction, oxygenFraction, inertGasFraction};
    }

    std::array<T, 6> temperatures() const {
        return {liquidFuelTemperature_Kelvin, vaporisedFuelTemperature_Kelvin,
                gasFuelTemperature_Kelvin, exhaustGasTemperature_Kelvin,
                oxidizerTemperature_Kelvin, oxidizerTemperature_Kelvin};
    }

    void setMassFractions(const std::array<T, 6>& fractions) {
        liquidFuelFraction = fractions[0];
        vaporisedFuelFraction = fractions[1];
        gasFuelFraction = fractions[2];
        exhaustGasFraction = fractions[3];
        oxygenFraction = fractions[4];
        inertGasFraction = fractions[5];
    }

    void setTemperature(T kelvin) {
        if (!std::isfinite(kelvin) || kelvin <= T(0)) {
            throw std::runtime_error("Thermodynamic integration produced an invalid temperature");
        }
        liquidFuelTemperature_Kelvin = vaporisedFuelTemperature_Kelvin
            = gasFuelTemperature_Kelvin = exhaustGasTemperature_Kelvin
            = oxidizerTemperature_Kelvin = kelvin;
    }

    void validateComposition() const {
        if (octaneRating > 100) {
            throw std::invalid_argument("The PRF surrogate supports octane numbers from 0 to 100");
        }
        const auto fractions = massFractions();
        const auto kelvin = temperatures();
        T total = T(0);
        for (std::size_t i = 0; i < fractions.size(); ++i) {
            if (!std::isfinite(fractions[i]) || fractions[i] < T(0) || fractions[i] > T(1)
                || !std::isfinite(kelvin[i]) || kelvin[i] <= T(0)) {
                throw std::invalid_argument("Mass fractions and absolute temperatures must be physical");
            }
            total += fractions[i];
        }
        if (total != T(0) && std::abs(total - T(1)) > T(64) * std::numeric_limits<T>::epsilon()) {
            throw std::invalid_argument("Nonempty parcel mass fractions must sum to one");
        }
    }

    void validateParcel() const {
        validateComposition();
        const auto fractions = massFractions();
        const bool empty = std::all_of(fractions.begin(), fractions.end(), [](T value) { return value == T(0); });
        if (!std::isfinite(mass_kg) || mass_kg < T(0)
            || (empty != (mass_kg == T(0)))) {
            throw std::invalid_argument("Parcel needs finite nonnegative mass consistent with its composition");
        }
    }
};

} // namespace SimulatorSandbox
