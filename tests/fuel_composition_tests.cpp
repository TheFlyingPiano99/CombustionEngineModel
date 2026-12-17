#include "fuel_composition.hpp"
#include "gas_connection.hpp"
#include "combustion_engine.hpp"
#include "constants.hpp"
#include "engine_audio_synthesis.hpp"
#include "CFD_simulation.hpp"
#include "engineer_girl.hpp"
#include "test_stand.hpp"
#include "character_animation.hpp"
#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <optional>
#include <numeric>
#include <iostream>
#include <numbers>
#include <chrono>
#include <limits>
#include <thread>
#include <vector>
#include <cmath>

namespace {
void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void near(double actual, double expected, double tolerance, const char* message) {
    require(std::isfinite(actual) && std::abs(actual - expected) <= tolerance, message);
}

template<class T>
double totalMass(const FuelComposition<T>& fuel) {
    return double(fuel.liquidFuelFraction) + double(fuel.vaporisedFuelFraction)
           + double(fuel.gasFuelFraction) + double(fuel.exhaustGasFraction)
           + double(fuel.oxygenFraction) + double(fuel.inertGasFraction);
}

template<unsigned int octane>
FuelComposition<double> gasMixture(double temperature) {
    FuelComposition<double> fuel;
    fuel.octaneRating = octane;
    fuel.gasFuelFraction = 0.05;
    fuel.oxygenFraction = 0.22;
    fuel.inertGasFraction = 0.73;
    fuel.gasFuelTemperature_Kelvin = temperature;
    fuel.oxidizerTemperature_Kelvin = temperature;
    fuel.mass_kg = 0.0005;
    return fuel;
}

// Volume at which the parcel's current state has the requested absolute pressure.
template<class T>
T volumeFor(const FuelComposition<T>& fuel, T pressure_kPa) {
    return fuel.getPressure_kPa(T(1)) / pressure_kPa;
}

template<class T>
void setMass(PipeComponent<T>& pipe, T mass_kg) {
    auto composition = pipe.getComposition();
    composition.mass_kg = mass_kg;
    pipe.setComposition(composition);
}

void phaseChangeConservesEnergy() {
    FuelComposition<double> liquid;
    liquid.octaneRating = 100;
    liquid.liquidFuelFraction = 0.1;
    liquid.inertGasFraction = 0.9;
    liquid.mass_kg = 0.001;
    liquid.liquidFuelTemperature_Kelvin = liquid.oxidizerTemperature_Kelvin = 350;
    const double initialEnergy = liquid.getInternalEnergy_J();
    auto compressed = liquid;
    liquid.evolve(0.0001, 350, 0.001, false, 0);
    compressed.evolve(0.0001, 350, 0.00001, false, 0);
    require(liquid.vaporisedFuelFraction > 0, "Warm liquid must evaporate into dry gas");
    require(liquid.getTemperature_Kelvin() < 350, "Evaporation must absorb sensible heat");
    require(compressed.vaporisedFuelFraction < liquid.vaporisedFuelFraction,
            "A smaller volume must suppress evaporation");
    near(totalMass(liquid), 1, 1e-14, "Phase change must conserve mass");
    near(liquid.getInternalEnergy_J(), initialEnergy, 1e-10,
         "Rigid adiabatic evaporation must conserve internal energy");

    FuelComposition<double> vapor;
    vapor.octaneRating = 100;
    vapor.vaporisedFuelFraction = 1;
    vapor.vaporisedFuelTemperature_Kelvin = 300;
    vapor.mass_kg = 0.001;
    const double vaporEnergy = vapor.getInternalEnergy_J();
    vapor.evolve(0.0001, 300, 0.001, false, 0);
    require(vapor.liquidFuelFraction > 0, "Supersaturated pure vapor must condense");
    require(vapor.getTemperature_Kelvin() > 300, "Condensation must release latent heat");
    near(vapor.getInternalEnergy_J(), vaporEnergy, 1e-10, "Condensation must conserve internal energy");

    FuelComposition<double> boiling;
    boiling.octaneRating = 100;
    boiling.liquidFuelFraction = 1;
    boiling.liquidFuelTemperature_Kelvin = 400;
    boiling.mass_kg = 0.001;
    const double boilingEnergy = boiling.getInternalEnergy_J();
    boiling.evolve(0.0001, 400, 0.001, false, 0);
    require(boiling.vaporisedFuelFraction > 0, "Pure superheated liquid must boil");
    near(boiling.getInternalEnergy_J(), boilingEnergy, 1e-10, "Boiling must conserve internal energy");

    FuelComposition<double> cold;
    cold.octaneRating = 100;
    cold.liquidFuelFraction = 1;
    cold.liquidFuelTemperature_Kelvin = 200;
    cold.mass_kg = 0.001;
    cold.evolve(0.0001, 200, 0.001, false, 0);
    require(cold.getTemperature_Kelvin() > 0, "Energy-limited vaporization must not produce negative temperature");
}

void heatExchangeAndMixing() {
    FuelComposition<double> inert;
    inert.octaneRating = 100;
    inert.inertGasFraction = 1;
    inert.oxidizerTemperature_Kelvin = 500;
    inert.mass_kg = 0.001;
    inert.evolve(0.02, 300, 0.001);
    near(inert.oxidizerTemperature_Kelvin, 300 + 200 * std::exp(-0.02 / 0.1),
         1e-10, "Sensible heat exchange must follow Newton cooling");

    FuelComposition<double> mixed;
    mixed.octaneRating = 100;
    mixed.gasFuelFraction = mixed.inertGasFraction = 0.5;
    mixed.gasFuelTemperature_Kelvin = 400;
    mixed.oxidizerTemperature_Kelvin = 300;
    mixed.mass_kg = 0.001;
    const double energy = mixed.getInternalEnergy_J();
    mixed.evolve(0.0001, mixed.getTemperature_Kelvin(), 0.001, false, 0);
    near(mixed.getInternalEnergy_J(), energy, 1e-10, "Internal thermal mixing must conserve energy");
    near(mixed.gasFuelTemperature_Kelvin, mixed.oxidizerTemperature_Kelvin, 0,
         "Phases must share a thermal equilibrium temperature");
}

void combustionConservesMassAndEnergy() {
    auto fuel = gasMixture<100>(400);
    const double initialEnergy = fuel.getInternalEnergy_J();
    const double initialPressure = fuel.getPressure_kPa(0.0005);
    const double pressure = fuel.evolve(0.0001, 400, 0.0005, true, 0);
    const double burned = 0.05 - fuel.gasFuelFraction;
    const double oxygenPerFuel = 12.5 * 31.998 / 114.2285;
    require(burned > 0 && fuel.flameIgnited, "Spark must initiate combustion");
    near(0.22 - fuel.oxygenFraction, burned * oxygenPerFuel, 1e-14,
         "Combustion must consume stoichiometric oxygen");
    near(fuel.exhaustGasFraction, burned * (1 + oxygenPerFuel), 1e-14,
         "Exhaust must contain both reacted fuel and oxygen mass");
    near(totalMass(fuel), 1, 1e-14, "Combustion must conserve total mass");
    near(fuel.getInternalEnergy_J(), initialEnergy + fuel.mass_kg * burned * 44300000, 1e-10,
         "Constant-volume combustion must conserve internal plus chemical energy");
    near(pressure, fuel.getPressure_kPa(0.0005), 0, "Evolution must return the post-step pressure");
    require(pressure > initialPressure && fuel.getTemperature_Kelvin() > 400,
            "Combustion in a rigid volume must raise temperature and pressure");
    const double before = fuel.gasFuelFraction;
    fuel.evolve(0.0001, 400, 0.0005);
    require(fuel.gasFuelFraction < before, "Established combustion must persist without another spark");

    auto starved = gasMixture<100>(400);
    starved.gasFuelFraction = 0.1;
    starved.oxygenFraction = 0.001;
    starved.inertGasFraction = 0.899;
    starved.evolve(0.0001, 400, 0.0005, true);
    near(starved.oxygenFraction, 0, 1e-18, "Combustion must stop at the oxygen limit");
    near(starved.gasFuelFraction, 0.1 - 0.001 / oxygenPerFuel, 1e-14,
         "Oxygen-starved fuel must remain unburned");
    require(!starved.flameIgnited, "The flame must extinguish when oxygen is exhausted");
    near(totalMass(starved), 1, 1e-14, "Oxygen-limited combustion must conserve mass");

    auto burnout = gasMixture<100>(400);
    burnout.evolve(0.0001, 400, 0.0005, true, 0);
    burnout.evolve(0.05, 400, 0.0005, false, 0);
    require(!burnout.flameIgnited && burnout.gasFuelFraction > 0,
            "The flame must go out below the lean limit, not linger until the last fuel trace burns");
}

void vaporAndGasBothBurn() {
    auto fuel = gasMixture<100>(700);
    fuel.gasFuelFraction = fuel.vaporisedFuelFraction = 0.025;
    fuel.vaporisedFuelTemperature_Kelvin = 700;
    fuel.evolve(0.0001, 700, 0.0005, true);
    require(fuel.gasFuelFraction < 0.025 && fuel.vaporisedFuelFraction < 0.025,
            "Both combustible gas fields must participate in combustion");
    near(totalMass(fuel), 1, 1e-14, "Mixed vapor/gas combustion must conserve mass");
}

void ignitionDependsOnOctanePressureAndTemperature() {
    const auto evolveAt = [](auto& fuel, double dt, double kelvin, double pressure_kPa) {
        fuel.evolve(dt, kelvin, volumeFor(fuel, pressure_kPa));
    };
    auto lowOctane = gasMixture<70>(900);
    auto highOctane = gasMixture<100>(900);
    evolveAt(lowOctane, 0.0015, 900, 3000);
    evolveAt(highOctane, 0.0015, 900, 3000);
    require(lowOctane.flameIgnited && lowOctane.exhaustGasFraction > 0,
            "Low-octane fuel must autoignite sooner");
    require(!highOctane.flameIgnited && highOctane.exhaustGasFraction == 0,
            "High-octane fuel must resist autoignition at the same conditions");
    auto base = gasMixture<100>(900);
    auto hot = gasMixture<100>(1100);
    auto compressed = base;
    evolveAt(base, 0.0001, 900, 3000);
    evolveAt(hot, 0.0001, 1100, 3000);
    evolveAt(compressed, 0.0001, 900, 6000);
    const double delay = 0.01768 * std::pow(3000 / 101.325, -1.7) * std::exp(3800.0 / 900);
    near(base.autoignitionIntegral, 0.0001 / delay, 1e-12,
         "Induction must use seconds, atmospheres and the stated delay correlation");
    require(hot.autoignitionIntegral > base.autoignitionIntegral
            && compressed.autoignitionIntegral > base.autoignitionIntegral,
            "Higher temperature and pressure must shorten ignition delay");
    auto heptane = gasMixture<0>(900);
    evolveAt(heptane, 0.0001, 900, 3000);
    require(heptane.flameIgnited, "ON zero must have a finite positive ignition delay");

    auto almostIgnited = gasMixture<100>(900);
    almostIgnited.autoignitionIntegral = 0.99;
    evolveAt(almostIgnited, 0.0001, 900, 3000);
    const double burnTime = 0.0001 - 0.01 * delay;
    near(almostIgnited.gasFuelFraction, 0.05 * std::exp(-burnTime / 0.002), 1e-12,
         "Fuel must burn only during the part of the timestep after ignition");
}

void noUncommandedCombustion() {
    auto cold = gasMixture<95>(300);
    cold.evolve(0.1, 300, 0.0005);
    near(cold.gasFuelFraction, 0.05, 0, "Cold unignited fuel must not burn");
    require(cold.autoignitionIntegral == 0 && !cold.flameIgnited,
            "Cold fuel must not accumulate autoignition progress");
    FuelComposition<double> noOxygen;
    noOxygen.gasFuelFraction = 1;
    noOxygen.gasFuelTemperature_Kelvin = 1200;
    noOxygen.mass_kg = 0.0005;
    noOxygen.evolve(0.01, 1200, volumeFor(noOxygen, 3000.0), true);
    near(noOxygen.gasFuelFraction, 1, 0, "Fuel without oxygen must not burn, even with a spark");
    require(noOxygen.exhaustGasFraction == 0, "Fuel alone cannot create exhaust");
}

void timestepConsistencyAndFloat() {
    auto single = gasMixture<95>(900);
    auto divided = single;
    const double volume = volumeFor(single, 3000.0);
    single.evolve(0.004, 900, volume, true);
    for (int step = 0; step < 40; ++step) {
        divided.evolve(0.0001, 900, volume, true);
    }
    near(single.gasFuelFraction, divided.gasFuelFraction, 1e-8,
         "Subdividing a timestep must preserve fuel consumption");
    near(single.exhaustGasTemperature_Kelvin, divided.exhaustGasTemperature_Kelvin,
         0.1, "Subdividing a timestep must preserve heat release");

    FuelComposition<float> fuel;
    fuel.gasFuelFraction = 0.05f;
    fuel.oxygenFraction = 0.22f;
    fuel.inertGasFraction = 0.73f;
    fuel.mass_kg = 0.0005f;
    float pressure = 0;
    for (int step = 0; step < 100; ++step) {
        pressure = fuel.evolve(0.0001f, Constants::roomTemperature_Kelvin, 0.0005f, step == 0, 0);
    }
    near(totalMass(fuel), 1, 64 * std::numeric_limits<float>::epsilon(),
         "Float integration must conserve mass over repeated calls");
    require(std::isfinite(pressure) && pressure > 500,
            "Float volume evolution must produce a finite combustion pressure rise");
}

void invalidInputsAndNoOps() {
    auto fuel = gasMixture<95>(300);
    fuel.evolve(0, 300, 0.0005, true);
    require(!fuel.flameIgnited && fuel.gasFuelFraction == 0.05,
            "A zero timestep must not mutate state or latch a spark");
    FuelComposition<double> empty;
    near(empty.evolve(0.01, 400, 0.001, true), 0, 0, "An empty parcel must have zero pressure");
    require(totalMass(empty) == 0 && !empty.flameIgnited, "An empty parcel must be a no-op");
    const auto rejects = [](auto operation) {
        bool rejected = false;
        try {
            operation();
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "Invalid physical input must throw invalid_argument");
    };
    rejects([&] { fuel.evolve(-1, 300, 0.0005); });
    rejects([&] { fuel.evolve(11, 300, 0.0005); });
    rejects([&] { fuel.evolve(0.01, 0, 0.0005); });
    rejects([&] { fuel.evolve(0.01, 300, 0); });
    rejects([&] { fuel.evolve(0.01, 300, 0.0005, false, -1); });
    rejects([&] { fuel.evolve(std::numeric_limits<double>::quiet_NaN(), 300, 0.0005); });
    rejects([&] { fuel.evolve(0.01, std::numeric_limits<double>::infinity(), 0.0005); });
    rejects([&] { fuel.changeVolume_m3(0.0005, 0); });
    rejects([&] { fuel.changeVolume_m3(0, 0.0005); });
    fuel.oxygenFraction = -1;
    rejects([&] { fuel.evolve(0.01, 300, 0.0005); });
    require(fuel.gasFuelFraction == 0.05 && fuel.oxygenFraction == -1,
            "Rejected input must not partially mutate the parcel");
    fuel.oxygenFraction = 0.1;
    rejects([&] { fuel.evolve(0.01, 300, 0.0005); });
    fuel.oxygenFraction = 0.22;
    fuel.gasFuelTemperature_Kelvin = -10;
    rejects([&] { fuel.evolve(0.01, 300, 0.0005); });
    fuel.gasFuelTemperature_Kelvin = 300;
    fuel.autoignitionIntegral = 2;
    rejects([&] { fuel.evolve(0.01, 300, 0.0005); });
    fuel.autoignitionIntegral = 0;
    fuel.gasFuelTemperature_Kelvin = std::numeric_limits<double>::max();
    bool numericalFailure = false;
    try {
        fuel.evolve(0.01, 300, 0.0005);
    } catch (const std::runtime_error&) {
        numericalFailure = true;
    }
    require(numericalFailure, "Nonfinite numerical results must be surfaced explicitly");
    require(fuel.gasFuelFraction == 0.05
            && fuel.gasFuelTemperature_Kelvin == std::numeric_limits<double>::max(),
            "Numerical failure must leave the original state unchanged");
}

void idealGasPressure() {
    FuelComposition<double> nitrogen;
    nitrogen.inertGasFraction = 1;
    nitrogen.oxidizerTemperature_Kelvin = 300;
    nitrogen.mass_kg = 0.001;
    const double gasConstant = 8314.462618 / 28.0134;
    near(nitrogen.getPressure_kPa(0.001), gasConstant * 300 / 1000, 1e-12,
         "Pressure must follow the ideal gas law with kPa units");
    near(nitrogen.getPressure_kPa(0.0005), 2 * gasConstant * 300 / 1000, 1e-12,
         "Halving volume at fixed temperature must double pressure");
    nitrogen.inertGasFraction = 0.9;
    nitrogen.liquidFuelFraction = 0.1;
    near(nitrogen.getPressure_kPa(0.0005), 1.8 * gasConstant * 300 / 1000, 1e-12,
         "Liquid fuel must not contribute ideal-gas pressure");
}

void adiabaticVolumeChange() {
    FuelComposition<double> nitrogen;
    nitrogen.inertGasFraction = 1;
    nitrogen.oxidizerTemperature_Kelvin = 500;
    nitrogen.mass_kg = 0.001;
    const double gasConstant = 8314.462618 / 28.0134;
    const double cv = 1040 - gasConstant;
    const double initialEnergy = nitrogen.getInternalEnergy_J();
    const double initialPressure = nitrogen.getPressure_kPa(0.0005);
    const double expectedTemperature = 500 * std::pow(0.5, gasConstant / cv);
    const double expandedPressure = nitrogen.changeVolume_m3(0.0005, 0.001);
    near(nitrogen.getTemperature_Kelvin(), expectedTemperature, 1e-10,
         "Adiabatic expansion must follow T*V^(gamma-1)=constant");
    near(expandedPressure, initialPressure * std::pow(0.5, 1040 / cv), 1e-10,
         "Adiabatic pressure must follow P*V^gamma=constant");
    near(expandedPressure, nitrogen.getPressure_kPa(0.001), 1e-12,
         "A volume change must return the pressure at the new volume");
    const double work = initialEnergy - nitrogen.getInternalEnergy_J();
    near(work, nitrogen.mass_kg * cv * (500 - expectedTemperature), 1e-10,
         "Expansion work must equal the lost internal energy");
    require(work > 0, "Expansion must produce positive work");
    nitrogen.changeVolume_m3(0.001, 0.0005);
    near(nitrogen.getTemperature_Kelvin(), 500, 1e-10, "Reversible compression must restore temperature");
    near(nitrogen.getInternalEnergy_J(), initialEnergy, 1e-10, "Compression must return the expansion work");

    auto charge = gasMixture<70>(900);
    const auto unchanged = charge;
    charge.changeVolume_m3(0.0005, 0.00025);
    require(charge.gasFuelFraction == unchanged.gasFuelFraction && charge.autoignitionIntegral == 0
            && !charge.flameIgnited && charge.getTemperature_Kelvin() > 900,
            "A volume change must only compress the gas, not run combustion or ignition");
}

FuelComposition<double> nitrogenVolume(double mass, double temperature) {
    FuelComposition<double> result;
    result.inertGasFraction = 1;
    result.mass_kg = mass;
    result.oxidizerTemperature_Kelvin = temperature;
    return result;
}

void pressureDrivenExchangeConservesState() {
    PipeComponent<double> donorPipe(nitrogenVolume(0.002, 500));
    PipeComponent<double> receiverPipe(nitrogenVolume(0.0005, 300));
    const auto& donor = donorPipe.getComposition();
    const auto& receiver = receiverPipe.getComposition();
    const double totalEnergy = donor.getInternalEnergy_J() + receiver.getInternalEnergy_J();
    const double initialDifference = donor.getPressure_kPa(0.001) - receiver.getPressure_kPa(0.001);
    GasConnection<double> connection(donorPipe, receiverPipe, 0.000002);
    const double transferred = connection.exchangeGas(0.002);
    require(transferred < 0 && donor.mass_kg < 0.002 && receiver.mass_kg > 0.0005,
            "Gas must flow from high pressure to low pressure and update both volumes");
    near(connection.getMassFlowRate_kg_s(), -transferred / 0.002, 0,
         "The connection must store a rate positive from its first component toward its second");
    const double rateBeforeNoOp = connection.getMassFlowRate_kg_s();
    connection.exchangeGas(0);
    near(connection.getMassFlowRate_kg_s(), rateBeforeNoOp, 0,
         "A zero timestep must preserve the last connection rate");
    near(donor.mass_kg + receiver.mass_kg, 0.0025, 1e-17, "Exchange must conserve total mass");
    near(donor.getInternalEnergy_J() + receiver.getInternalEnergy_J(), totalEnergy, 1e-10,
         "Exchange must conserve total internal energy including flow work");
    near(transferred, donor.mass_kg - 0.002, 1e-18, "Returned mass must be signed into the bound volume");
    require(donor.getTemperature_Kelvin() < 500 && receiver.getTemperature_Kelvin() > 300,
            "Blowdown must cool the donor and incoming enthalpy must heat the receiver");
    require(donor.getPressure_kPa(0.001) - receiver.getPressure_kPa(0.001) < initialDifference,
            "Exchange must reduce the pressure difference");
    near(donorPipe.getPressure_kPa(), donor.getPressure_kPa(0.001), 0,
         "Exchange must update the donor component's stored pressure");
    near(receiverPipe.getPressure_kPa(), receiver.getPressure_kPa(0.001), 0,
         "Exchange must update the receiving component's stored pressure");
    require(donorPipe.getPressure_kPa() - receiverPipe.getPressure_kPa() > 0.5 * initialDifference,
            "A single exchange step must not jump to pressure equilibrium");
    const auto donorBeforeDrain = donor;
    const double rateBeforeDrain = connection.getMassFlowRate_kg_s();
    bool drainRejected = false;
    try {
        connection.exchangeGas(10);
    } catch (const std::invalid_argument&) {
        drainRejected = true;
    }
    require(drainRejected && donor.mass_kg == donorBeforeDrain.mass_kg
            && connection.getMassFlowRate_kg_s() == rateBeforeDrain,
            "A step that would drain the donor must be rejected without changing state");
    for (int step = 0; step < 10000; ++step) {
        connection.exchangeGas(0.001);
    }
    require(std::abs(donorPipe.getPressure_kPa() - receiverPipe.getPressure_kPa()) < 0.01 * initialDifference,
            "Repeated small exchange steps must approach equal pressure");
    near(donor.getInternalEnergy_J() + receiver.getInternalEnergy_J(), totalEnergy, 1e-9,
         "Repeated exchange steps must conserve energy");
    require(donor.mass_kg > 0 && receiver.mass_kg > 0, "Exchange cannot overdraw a gas volume");

    FuelComposition<double> liquidMixture;
    liquidMixture.liquidFuelFraction = 0.4;
    liquidMixture.inertGasFraction = 0.6;
    liquidMixture.mass_kg = 0.001;
    PipeComponent<double> liquidPipe(liquidMixture);
    const auto& liquid = liquidPipe.getComposition();
    PipeComponent<double> vacuumPipe;
    const auto& vacuum = vacuumPipe.getComposition();
    GasConnection<double> liquidConnection(liquidPipe, vacuumPipe, 0.000001);
    liquidConnection.exchangeGas(0.001);
    near(liquid.mass_kg * liquid.liquidFuelFraction, 0.0004, 1e-18,
         "Pressure-driven gas exchange must retain liquid in its original volume");
    require(vacuum.mass_kg > 0 && vacuum.liquidFuelFraction == 0,
            "A vacuum may fill with gas but must not receive liquid");
    near(totalMass(vacuum), 1, 1e-14, "A filled vacuum must have normalized composition");

    liquidMixture = {};
    liquidMixture.liquidFuelFraction = 0.9;
    liquidMixture.inertGasFraction = 0.1;
    liquidMixture.mass_kg = 0.001;
    liquidMixture.oxidizerTemperature_Kelvin = 1000;
    liquidPipe.setComposition(liquidMixture);
    PipeComponent<double> gasPipe(nitrogenVolume(0.00028, 300));
    const auto& gas = gasPipe.getComposition();
    const double nonuniformEnergy = liquid.getInternalEnergy_J() + gas.getInternalEnergy_J();
    GasConnection<double> nonuniform(liquidPipe, gasPipe, 0.000001);
    require(nonuniform.exchangeGas(0.001) != 0,
            "Different initial phase temperatures must not stall pressure-driven exchange");
    near(liquid.getInternalEnergy_J() + gas.getInternalEnergy_J(), nonuniformEnergy, 1e-10,
         "Initial internal thermal mixing must conserve the connected volumes' energy");
}

void connectionFlowLawAndDirection() {
    PipeComponent<double> sourcePipe(nitrogenVolume(0.002, 300));
    PipeComponent<double> vacuumPipe;
    const auto& source = sourcePipe.getComposition();
    const auto& vacuum = vacuumPipe.getComposition();
    const auto initial = source;
    const double r = 8314.462618 / 28.0134;
    const double gamma = 1040 / (1040 - r);
    const double expectedRate = 0.7 * 0.000001 * source.getPressure_kPa(0.001) * 1000
        / std::sqrt(r * 300) * std::sqrt(gamma)
        * std::pow(2 / (gamma + 1), (gamma + 1) / (2 * (gamma - 1)));
    GasConnection<double> connection(sourcePipe, vacuumPipe, 0.000001);
    const double chokedMass = -connection.exchangeGas(0.000001);
    near(chokedMass, expectedRate * 0.000001, 1e-18,
         "Choked flow must follow the compressible-orifice law in SI units");

    PipeComponent<double> upstreamPipe(initial);
    PipeComponent<double> downstreamPipe(nitrogenVolume(0.0002, 300));
    const auto& upstream = upstreamPipe.getComposition();
    const auto& downstream = downstreamPipe.getComposition();
    GasConnection<double> choked(upstreamPipe, downstreamPipe, 0.000001);
    near(-choked.exchangeGas(0.000001), chokedMass, 1e-18,
         "Choked flow must be insensitive to downstream pressure below the critical ratio");
    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition(nitrogenVolume(0.0018, 300));
    GasConnection<double> subsonic(upstreamPipe, downstreamPipe, 0.000001);
    const double subsonicMass = -subsonic.exchangeGas(0.000001);
    require(subsonicMass > 0 && subsonicMass < chokedMass,
            "Subsonic flow near equal pressure must be smaller than choked flow");

    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition({});
    GasConnection<double> larger(upstreamPipe, downstreamPipe, 0.000002);
    near(-larger.exchangeGas(0.000001), 2 * chokedMass, 1e-18,
         "Opening area must control exchanged mass");
    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition({});
    GasConnection<double> reverse(downstreamPipe, upstreamPipe, 0.000001);
    near(reverse.exchangeGas(0.000001), chokedMass, 1e-18,
         "Flow must reverse automatically when the other volume has higher pressure");
    near(upstream.mass_kg, source.mass_kg, 1e-18, "Call orientation must not change donor evolution");
    near(downstream.getInternalEnergy_J(), vacuum.getInternalEnergy_J(), 1e-12,
         "Call orientation must not change received flow energy");
    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition({});
    GasConnection<double> restricted(upstreamPipe, downstreamPipe, 0.000001, 0.35);
    near(-restricted.exchangeGas(0.000001), chokedMass / 2, 1e-18,
         "Discharge coefficient must scale the exchanged mass");

    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition(nitrogenVolume(0.0005, 300));
    PipeComponent<double> dividedUpstreamPipe(upstream);
    PipeComponent<double> dividedDownstreamPipe(downstream);
    const auto& dividedUpstream = dividedUpstreamPipe.getComposition();
    const auto& dividedDownstream = dividedDownstreamPipe.getComposition();
    GasConnection<double> singleStep(upstreamPipe, downstreamPipe, 0.00001);
    GasConnection<double> divided(dividedUpstreamPipe, dividedDownstreamPipe, 0.00001);
    singleStep.exchangeGas(0.01);
    for (int step = 0; step < 100; ++step) {
        divided.exchangeGas(0.0001);
    }
    near(upstream.getPressure_kPa(0.001), dividedUpstream.getPressure_kPa(0.001), 0.05,
         "Pressure-driven integration must remain accurate under timestep subdivision");
    near(downstream.getPressure_kPa(0.001), dividedDownstream.getPressure_kPa(0.001), 0.05,
         "Receiver pressure must remain accurate under timestep subdivision");
}

void smallFloatOutflowFromLargeReservoir() {
    const auto runExchange = []<class T>() {
        constexpr T volume = T(1'000'000);
        PipeComponent<T> reservoir(FuelComposition<T>::createEnvironmentAir(T(350), volume), T(350), volume);
        auto gas = FuelComposition<T>::createEnvironmentAir(T(300), T(0.0025));
        gas.mass_kg *= T(0.5);
        PipeComponent<T> receiver(gas, T(300), T(0.0025));
        GasConnection<T> connection(reservoir, receiver, T(0.006));
        const T exchanged = connection.exchangeGas(T(1e-5));
        require(exchanged < T(0) && connection.getMassFlowRate_kg_s() > T(0),
                "Tiny reservoir outflows must report their mass and direction even below the donor's mass precision");
        return receiver.getTemperature_Kelvin();
    };
    const float floatTemperature = runExchange.template operator()<float>();
    const double doubleTemperature = runExchange.template operator()<double>();
    near(floatTemperature, doubleTemperature, 1e-3,
         "A tiny float outflow must transfer the same energy as the double-precision reference");
}

void exchangeIsIndependentOfThermodynamics() {
    auto hot = gasMixture<100>(900);
    hot.mass_kg = 0.001;
    hot.flameIgnited = true;
    FuelComposition<double> vacuum;
    vacuum.octaneRating = 100;
    PipeComponent<double> hotPipe(hot);
    PipeComponent<double> vacuumPipe(vacuum);
    GasConnection<double> connection(hotPipe, vacuumPipe, 0.000001);
    const double initialFuel = hot.mass_kg * hot.gasFuelFraction;
    const double initialOxygen = hot.mass_kg * hot.oxygenFraction;
    connection.exchangeGas(0.001);
    hot = hotPipe.getComposition();
    vacuum = vacuumPipe.getComposition();
    near(hot.mass_kg * hot.gasFuelFraction + vacuum.mass_kg * vacuum.gasFuelFraction,
         initialFuel, 1e-18, "Exchange must transfer fuel without burning it");
    near(hot.mass_kg * hot.oxygenFraction + vacuum.mass_kg * vacuum.oxygenFraction,
         initialOxygen, 1e-18, "Exchange must conserve oxygen without reacting it");
    require(hot.exhaustGasFraction == 0 && vacuum.exhaustGasFraction == 0
            && vacuum.autoignitionIntegral == 0 && !vacuum.flameIgnited,
            "Exchange must not run combustion or import flame history");
    const double mass = hot.mass_kg;
    hot.evolve(0.0001, 900, 0.001, false, 0);
    near(hot.mass_kg, mass, 0, "Thermodynamic evolution must not exchange gas");
    require(hot.exhaustGasFraction > 0, "Combustion must run only when thermodynamics are advanced");

    PipeComponent<double> firstPipe(nitrogenVolume(0.001, 600));
    PipeComponent<double> secondPipe(nitrogenVolume(0.002, 300));
    const auto& first = firstPipe.getComposition();
    const auto& second = secondPipe.getComposition();
    GasConnection<double> equal(firstPipe, secondPipe, 0.00001);
    near(equal.exchangeGas(1), 0, 0, "Equal-pressure volumes must not advect gas");
    near(first.oxidizerTemperature_Kelvin, 600, 0, "Equal-pressure exchange must not conduct heat");
    GasConnection<double> closed(firstPipe, secondPipe, 0);
    setMass(secondPipe, second.mass_kg / 2);
    near(closed.exchangeGas(1), 0, 0, "A closed connection must not transfer gas");
    GasConnection<double> zeroTime(firstPipe, secondPipe, 0.00001);
    near(zeroTime.exchangeGas(0), 0, 0, "A zero timestep must not transfer gas");

    FuelComposition<float> floatDonor;
    floatDonor.gasFuelFraction = 0.05f;
    floatDonor.oxygenFraction = 0.22f;
    floatDonor.inertGasFraction = 0.73f;
    floatDonor.mass_kg = 0.002f;
    auto floatReceiver = floatDonor;
    floatReceiver.mass_kg = 0.0001f;
    const double energy = floatDonor.getInternalEnergy_J() + floatReceiver.getInternalEnergy_J();
    PipeComponent<float> floatDonorPipe(floatDonor);
    PipeComponent<float> floatReceiverPipe(floatReceiver);
    GasConnection<float> floatConnection(floatDonorPipe, floatReceiverPipe, 0.0001f);
    const float floatInitialDifference = floatDonorPipe.getPressure_kPa() - floatReceiverPipe.getPressure_kPa();
    for (int step = 0; step < 500; ++step) {
        floatConnection.exchangeGas(0.001f);
    }
    floatDonor = floatDonorPipe.getComposition();
    floatReceiver = floatReceiverPipe.getComposition();
    near(floatDonor.mass_kg + floatReceiver.mass_kg, 0.0021, 5e-9,
         "Float pressure equalization must conserve mass");
    near(floatDonor.getInternalEnergy_J() + floatReceiver.getInternalEnergy_J(), energy, 0.01,
         "Float pressure equalization must conserve energy");
    require(std::abs(floatDonor.getPressure_kPa(0.001f) - floatReceiver.getPressure_kPa(0.001f))
                < 0.01f * floatInitialDifference,
            "Repeated float exchange steps must approach equal pressure");
}

void invalidParcelInputs() {
    const auto rejects = [](auto operation) {
        bool rejected = false;
        try {
            operation();
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "Invalid parcel input must throw invalid_argument");
    };
    PipeComponent<double> fuelPipe;
    require(fuelPipe.getPressure_kPa() == 0, "An empty component must have zero pressure");
    FuelComposition<double> fuel;
    fuel.inertGasFraction = 1;
    rejects([&] { fuel.getPressure_kPa(0.001); });
    rejects([&] { fuelPipe.setComposition(fuel); });
    require(fuelPipe.getComposition().mass_kg == 0 && fuelPipe.getPressure_kPa() == 0,
            "A rejected composition must leave the component unchanged");
    fuel.mass_kg = 0.001;
    fuelPipe.setComposition(fuel);
    near(fuelPipe.getPressure_kPa(), fuel.getPressure_kPa(0.001), 0,
         "Setting a composition must store its pressure");
    const double energy = fuel.getInternalEnergy_J();
    const double pressure = fuelPipe.getPressure_kPa();
    rejects([&] { fuelPipe.evolve(0.001, -1); });
    rejects([&] { fuelPipe.evolve(-0.001); });
    rejects([&] { fuelPipe.changeVolume_m3(0); });
    PipeComponent<double> emptyPipe;
    GasConnection<double> connection(fuelPipe, emptyPipe, 0.000001);
    rejects([&] { connection.exchangeGas(-0.002); });
    rejects([&] { connection.exchangeGas(std::numeric_limits<double>::infinity()); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, fuelPipe, 0.000001); });
    rejects([&] { setMass(emptyPipe, 0.001); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, emptyPipe, -1); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, emptyPipe, 0.000001, 1.1); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, emptyPipe, 0.000001, std::numeric_limits<double>::quiet_NaN()); });
    fuel.octaneRating = 101;
    rejects([&] { fuel.getPressure_kPa(0.001); });
    rejects([&] { fuel.evolve(0.001, 300, 0.001); });
    rejects([&] { fuelPipe.setComposition(fuel); });
    auto differentFuel = gasMixture<100>(300);
    differentFuel.mass_kg = 0.002;
    emptyPipe.setComposition(differentFuel);
    rejects([&] { connection.exchangeGas(0.001); });
    near(fuelPipe.getComposition().mass_kg, 0.001, 0, "Rejected gas exchange must not change mass");
    near(fuelPipe.getComposition().getInternalEnergy_J(), energy, 0,
         "Rejected operations must not change energy");
    near(fuelPipe.getPressure_kPa(), pressure, 0, "Rejected operations must not change stored pressure");
    near(fuelPipe.getVolume_m3(), 0.001, 0, "Rejected operations must not change geometry");
}

void pressureIntegrationAndFloat() {
    auto charge = gasMixture<100>(Constants::roomTemperature_Kelvin);
    charge.mass_kg = 0.0005;
    CombustionEngine<double> engine(charge, Constants::roomTemperature_Kelvin, 0.0005);
    const double before = engine.getExhaustPressure(0);
    engine.getPipeComponent(0).setSpark(true);
    engine.evolveState(0.001);
    require(engine.getExhaustPressure(0) > before,
            "Engine pressure must expose the evolved parcel pressure");
    require(engine.getExhaustComposition().octaneRating == 100,
            "Engine and pipe integration must preserve runtime octane");
    FuelComposition<double> air;
    air.oxygenFraction = 0.23;
    air.inertGasFraction = 0.77;
    air.mass_kg = 0.02;
    PipeComponent<double> airPipe(air);
    auto& pipe = engine.getPipeComponent(0);
    const double initialMass = pipe.getComposition().mass_kg;
    auto inlet = pipe.connectGas(airPipe, 0.000001);
    const double received = inlet.exchangeGas(0.001);
    require(received > 0, "A higher-pressure connected volume must supply the pipe");
    near(pipe.getComposition().mass_kg, initialMass + received, 1e-18,
         "A pipe connection must update its actual gas volume");
    near(pipe.getPressure_kPa(), pipe.getComposition().getPressure_kPa(pipe.getVolume_m3()), 0,
         "A pipe connection must keep the engine pipe's stored pressure valid");
    near(airPipe.getPressure_kPa(), airPipe.getComposition().getPressure_kPa(airPipe.getVolume_m3()), 0,
         "A pipe connection must keep the supplying pipe's stored pressure valid");
    const double filledMass = pipe.getComposition().mass_kg;
    bool rejected = false;
    try {
        inlet.exchangeGas(-0.001);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && pipe.getComposition().mass_kg == filledMass,
            "A failed pipe step must not change its composition");
    CombustionEngine<double> vacuum;
    vacuum.evolveState(0.001);
    near(vacuum.getExhaustPressure(0), 0, 0, "Default engine pipes must be valid empty parcels");
}

void explicitVolumeChangesAndStoredPressure() {
    const auto charge = nitrogenVolume(0.001, 500);
    PipeComponent<double> component(charge, 500, 0.001);
    PipeComponent<double> larger(charge, 500, 0.002);
    near(component.getPressure_kPa(), 2 * larger.getPressure_kPa(), 1e-12,
         "Identical mixtures must fill their component's available volume");
    const double initialEnergy = component.getComposition().getInternalEnergy_J();
    const double initialPressure = component.getPressure_kPa();
    const double gasConstant = 8314.462618 / 28.0134;
    const double cv = 1040 - gasConstant;
    PipeComponent<double> otherPipe(charge, 500, 0.002);
    auto port = component.connectGas(otherPipe, 0.000001);
    const double evolvedPressure = component.evolve(0.002, 0);
    near(component.getVolume_m3(), 0.001, 0, "Thermodynamic evolution must never change geometry");
    near(evolvedPressure, initialPressure, 1e-10,
         "Adiabatic rigid evolution of an inert gas must keep its pressure");
    near(component.getPressure_kPa(), evolvedPressure, 0,
         "Evolution must store the pressure it returns");
    const double expandedPressure = component.changeVolume_m3(0.002);
    near(component.getVolume_m3(), 0.002, 0, "An explicit volume change must update geometry");
    near(expandedPressure, initialPressure * std::pow(0.5, 1040 / cv), 1e-10,
         "Component expansion must update volume and adiabatic pressure together");
    near(component.getPressure_kPa(), expandedPressure, 0,
         "A volume change must store the pressure it returns");
    require(initialEnergy - component.getComposition().getInternalEnergy_J() > 0,
            "Expansion must do work on the surroundings");
    component.changeVolume_m3(0.001);
    near(component.getTemperature_Kelvin(), 500, 1e-10,
         "Reversible component compression must restore temperature");
    near(component.getComposition().getInternalEnergy_J(), initialEnergy, 1e-10,
         "Compression must return the expansion work");

    for (const double invalidVolume : {0.0, -0.001, std::numeric_limits<double>::infinity()}) {
        bool rejected = false;
        try {
            PipeComponent<double> invalid(charge, 500, invalidVolume);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "A component must reject invalid initial geometry");
        const double pressureBefore = component.getPressure_kPa();
        rejected = false;
        try {
            component.changeVolume_m3(invalidVolume);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected && component.getVolume_m3() == 0.001
                && component.getPressure_kPa() == pressureBefore,
                "Invalid volume changes must leave component geometry and pressure unchanged");
    }

    component.changeVolume_m3(0.002);
    otherPipe.setComposition(nitrogenVolume(0.001, component.getTemperature_Kelvin()));
    near(port.exchangeGas(0.001), 0, 1e-18,
         "An existing connection must use the component's current volume");
    otherPipe.changeVolume_m3(0.004);
    require(port.exchangeGas(0.001) < 0,
            "Gas exchange must use the receiving component's distinct volume");
    near(component.getVolume_m3(), 0.002, 0, "Gas transfer must not change component geometry");
    near(component.getPressure_kPa(), component.getComposition().getPressure_kPa(0.002), 0,
         "Gas transfer must keep the first component's stored pressure valid");
    near(otherPipe.getPressure_kPa(), otherPipe.getComposition().getPressure_kPa(0.004), 0,
         "Gas transfer must keep the second component's stored pressure valid");
    near(component.getComposition().mass_kg + otherPipe.getComposition().mass_kg, 0.002, 1e-17,
         "Unequal-volume exchange must conserve mass");

    PipeComponent<double> vacuum;
    near(vacuum.changeVolume_m3(0.002), 0, 0, "A vacuum must keep zero pressure when resized");
    near(vacuum.getVolume_m3(), 0.002, 0, "An empty component must retain its updated volume");

    CombustionEngine<double> engine(charge, 500, 0.001);
    engine.getPipeComponent(1).changeVolume_m3(0.002);
    engine.connecttPipeComponents(0, 1, 0.000001);
    engine.exchangeGas(0.001);
    require(engine.getPipeConnectionFlowRate(0) > 0,
            "Engine exchange must use component geometry, not just mixture mass");
    engine.evolveThermodynamics(0.001);
    near(engine.getPipeComponent(0).getVolume_m3(), 0.001, 0,
         "Engine exchange and evolution must preserve the first component's volume");
    near(engine.getPipeComponent(1).getVolume_m3(), 0.002, 0,
         "Engine exchange and evolution must preserve the second component's updated volume");
}

void engineConnectionsSurviveMovesAndExchange() {
    CombustionEngine<double> original(nitrogenVolume(0.001, 300));
    setMass(original.getPipeComponent(1), 0.0005);
    original.connecttPipeComponents(0, 1, 0.000001);
    auto* first = &original.getPipeComponent(0);
    auto* second = &original.getPipeComponent(1);
    const auto* link = &original.getGasConnection(0);
    original.exchangeGas(0.001);
    require(&original.getGasConnection(0) == link
            && &original.getGasConnection(0).getFirstComponent() == first
            && &original.getGasConnection(0).getSecondComponent() == second,
            "Engine exchange must preserve the connection's component identities");
    const double originalRate = original.getPipeConnectionFlowRate(0);

    auto moved = std::move(original);
    CombustionEngine<double> engine;
    engine = std::move(moved);
    require(&engine.getPipeComponent(0) == first && &engine.getPipeComponent(1) == second
            && &engine.getGasConnection(0).getFirstComponent() == first
            && &engine.getGasConnection(0).getSecondComponent() == second,
            "Moved connections must stay bound to the moved engine's components");
    near(engine.getPipeConnectionFlowRate(0), originalRate, 0,
         "Moving an engine must preserve connection diagnostics");
    setMass(engine.getPipeComponent(1), 0.002);
    engine.exchangeGas(0.001);
    require(engine.getPipeConnectionFlowRate(0) < 0,
            "A moved engine must exchange using its own component state");

    engine.connecttPipeComponents(1, 2, 0.000001);
    auto incompatibleFuel = gasMixture<100>(300);
    incompatibleFuel.mass_kg = 0.02;
    engine.getPipeComponent(2).setComposition(incompatibleFuel);
    bool rejected = false;
    try {
        engine.exchangeGas(0.001);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "An invalid later link must reject the engine exchange");
}

void networkExchangePrecedesThermodynamics() {
    auto charge = gasMixture<95>(Constants::roomTemperature_Kelvin);
    charge.mass_kg = 0.001;
    CombustionEngine<double> engine(charge);
    setMass(engine.getPipeComponent(1), 0.0005);
    engine.connecttPipeComponents(0, 1, 0.000001);
    engine.exchangeGas(0.001);
    const double firstMass = engine.getPipeComponent(0).getComposition().mass_kg;
    const double secondMass = engine.getPipeComponent(1).getComposition().mass_kg;
    require(firstMass < 0.001 && secondMass > 0.0005,
            "The engine exchange phase must process configured connections");
    const double forwardRate = engine.getPipeConnectionFlowRate(0);
    require(forwardRate > 0, "A positive pipe connection rate must flow from its first pipe to its second");
    near(forwardRate, (0.001 - firstMass) / 0.001, 1e-14,
         "Pipe connection flow rate must be based on mass leaving its first pipe");
    near(engine.getExhaustFlowRate(0), -forwardRate, 0,
         "The first pipe's net inflow must oppose its outgoing connection rate");
    near(engine.getExhaustFlowRate(1), forwardRate, 0,
         "The second pipe's net inflow must equal its incoming connection rate");
    near(firstMass + secondMass, 0.0015, 1e-17, "The network exchange phase must conserve mass");
    near(engine.getPipeComponent(2).getComposition().mass_kg, 0.001, 0,
         "Unconnected components must not exchange gas");
    require(engine.getExhaustComposition().exhaustGasFraction == 0,
            "The engine exchange phase must not evolve combustion");
    setMass(engine.getPipeComponent(0), 0.0001);
    setMass(engine.getPipeComponent(1), 0.0014);
    engine.exchangeGas(0.001);
    require(engine.getPipeConnectionFlowRate(0) < 0,
            "A negative pipe connection rate must flow from the second pipe to the first");
    const double firstMassAfterReverse = engine.getPipeComponent(0).getComposition().mass_kg;
    const double secondMassAfterReverse = engine.getPipeComponent(1).getComposition().mass_kg;
    engine.getPipeComponent(0).setSpark(true);
    engine.evolveThermodynamics(0.001);
    near(engine.getPipeComponent(0).getComposition().mass_kg, firstMassAfterReverse, 0,
         "The engine thermodynamic phase must not exchange gas");
    near(engine.getPipeComponent(1).getComposition().mass_kg, secondMassAfterReverse, 0,
         "All network component masses must remain fixed during thermodynamics");
    require(engine.getExhaustComposition().exhaustGasFraction > 0,
            "The separate thermodynamic phase must evolve combustion");
    const double firstMassBeforeFailure = engine.getPipeComponent(0).getComposition().mass_kg;
    const double secondMassBeforeFailure = engine.getPipeComponent(1).getComposition().mass_kg;
    engine.connecttPipeComponents(1, 2, 0.000001);
    auto incompatibleFuel = gasMixture<100>(Constants::roomTemperature_Kelvin);
    incompatibleFuel.mass_kg = 0.003;
    engine.getPipeComponent(2).setComposition(incompatibleFuel);
    const double failedLinkRate = engine.getPipeConnectionFlowRate(1);
    bool rejected = false;
    try {
        engine.exchangeGas(0.001);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && engine.getPipeComponent(2).getComposition().mass_kg == 0.003
            && engine.getPipeConnectionFlowRate(1) == failedLinkRate
            && engine.getPipeComponent(1).getComposition().mass_kg != secondMassBeforeFailure,
            "A failing connection must not commit, while earlier connections keep their exchange");
}

void twoStrokeEngineRunsOnItsOwnCombustion() {
    TwoStrokeEngineParameters<double> params;
    params.initialSpeed_rad_s = 300;
    auto engine = createTwoStrokeEngine<double>(params);
    const double pi = std::numbers::pi;
    const double area = 0.25 * pi * params.bore_m * params.bore_m;
    const double swept = area * params.stroke_m;
    auto& cylinder = engine.getPipeComponent(TwoStrokePipe::cylinder);
    auto& crankcase = engine.getPipeComponent(TwoStrokePipe::crankcase);
    near(cylinder.getVolume_m3(), swept / (params.compressionRatio - 1) * params.compressionRatio, 1e-12,
         "The two-stroke engine must start at bottom dead centre");
    near(crankcase.getVolume_m3(), swept / (params.crankcaseCompressionRatio - 1), 1e-12,
         "At bottom dead centre the crankcase is at its clearance volume");
    require(engine.getGasConnection(TwoStrokeConnection::exhaustValve).getOpeningArea_m2() > 0
            && engine.getGasConnection(TwoStrokeConnection::transferPort).getOpeningArea_m2() > 0
            && engine.getGasConnection(TwoStrokeConnection::intakeValve).getOpeningArea_m2() == 0,
            "At bottom dead centre the exhaust valve and transfer ports are open and the intake valve is closed");

    const double startSpeed = engine.getCranckshaftSpeed_rad_s();
    for (int i = 0; i < 20'000; ++i) {
        engine.evolveState(1e-5);
    }
    const double drop = 0.5 * (1 - std::cos(engine.getCrankshaft()->getAngle_rad()));
    require(engine.getCranckshaftSpeed_rad_s() > startSpeed,
            "Combustion must accelerate the unloaded two-stroke engine");
    require(engine.getPipeComponent(TwoStrokePipe::exhaust).getComposition().exhaustGasFraction > 0,
            "Burned gas must be scavenged into the exhaust pipe");
    require(std::abs(cylinder.getVolume_m3() - (swept / (params.compressionRatio - 1) + swept * drop))
                < 0.15 * swept,
            "The chamber volume must follow the piston");
}

void fuelInjectorAlwaysHoldsFreshMixture() {
    auto injector = PipeFactory::createFuelInjector<double>();
    const auto fresh = injector.getComposition();
    const double freshPressure = injector.getPressure_kPa();
    auto burnt = FuelComposition<double>::createEnvironmentAir(900, 0.001);
    burnt.exhaustGasFraction = 0.5;
    burnt.oxygenFraction = 0.1;
    burnt.inertGasFraction = 0.4;
    burnt.mass_kg *= 3;
    PipeComponent<double> crankcase(burnt, 900, 0.001);
    GasConnection<double> link(injector, crankcase, 1e-4);
    const double crankcaseMass = crankcase.getComposition().mass_kg;
    link.exchangeGas(1e-4);
    require(link.getMassFlowRate_kg_s() < 0 && crankcase.getComposition().mass_kg < crankcaseMass,
            "Backflow must leave the crankcase");
    require(injector.getComposition().exhaustGasFraction == 0
            && injector.getComposition().mass_kg == fresh.mass_kg
            && injector.getPressure_kPa() == freshPressure,
            "Backflow must not contaminate or pressurize the fuel injector");

    injector.setSpark(true);
    injector.evolve(1e-3);
    near(injector.getTemperature_Kelvin(), fresh.getTemperature_Kelvin(), 0,
         "A fuel injector must not evolve away from its fresh state");

    auto engine = createTwoStrokeEngine<double>();
    for (int i = 0; i < 10'000; ++i) {
        engine.evolveState(1e-5);
    }
    const auto& intake = engine.getPipeComponent(TwoStrokePipe::intake);
    require(intake.getComposition().exhaustGasFraction == 0 && intake.getComposition().gasFuelFraction > 0,
            "The engine's intake must keep supplying fresh mixture");
    near(intake.getPressure_kPa(), PipeFactory::ambientPressure_kPa<double>(), 1e-9,
         "The engine's intake must stay at ambient pressure");
}

// Audio settings without atmosphere, compressor, exhaust resonance and propeller, so the output is the filtered
// pulse times the gain.
EngineAudioSynthesis::Settings dryAudioSettings() {
    EngineAudioSynthesis::Settings settings;
    settings.enablePlayback = false;
    settings.gain_per_kPa = 0.08f;
    settings.enableAtmosphere = false;
    settings.enableCompressor = false;
    settings.enablePropeller = false;
    return settings;
}

// Peak of the steady-state output for a tone around an atmospheric mean pressure, fed in simulation-sized chunks.
std::pair<std::size_t, double> synthesizeTone(double frequency_Hz, double amplitude_kPa, double& mean,
                                              float volume = 1,
                                              const EngineAudioSynthesis::Settings& settings = dryAudioSettings()) {
    EngineAudioSynthesis audio(settings);
    audio.setVolume(volume);
    const double dt = 1e-5;
    std::vector<float> chunk;
    std::vector<float> output;
    for (int i = 0; i < 100'000; ++i) {
        chunk.push_back(static_cast<float>(101.325 + amplitude_kPa * std::sin(2 * std::numbers::pi * frequency_Hz * i * dt)));
        if (chunk.size() == 1'000) {
            const auto& samples = audio.synthesizeSamples(chunk, dt);
            output.insert(output.end(), samples.begin(), samples.end());
            chunk.clear();
        }
    }
    double peak = 0;
    mean = 0;
    const std::size_t settled = output.size() / 2;
    for (std::size_t i = settled; i < output.size(); ++i) {
        peak = std::max(peak, std::abs(static_cast<double>(output[i])));
        mean += output[i];
    }
    mean /= static_cast<double>(output.size() - settled);
    return {output.size(), peak};
}

void audioSynthesisResamplesExhaustPulses() {
    double mean = 0;
    const auto [count, peak] = synthesizeTone(200, 1, mean);
    require(count >= 47'999 && count <= 48'001, "One simulated second must produce one second of 48 kHz audio");
    near(peak, 0.08, 0.002, "Audible exhaust pulses must pass with the configured gain");
    near(mean, 0, 1e-3, "The mean exhaust pressure must be removed");

    double ultrasonicMean = 0;
    const auto [ultrasonicCount, ultrasonicPeak] = synthesizeTone(45'000, 1, ultrasonicMean);
    require(ultrasonicPeak < 0.1 * 0.08, "Pulses above the output Nyquist frequency must not alias");

    EngineAudioSynthesis::Settings fullChain;
    fullChain.enablePlayback = false;
    const auto [loudCount, loudPeak] = synthesizeTone(200, 100, mean, 1, fullChain);
    require(loudPeak <= std::pow(10.0, fullChain.limiterCeiling_dBFS / 20) + 1e-6,
            "The limiter must keep very strong pulses below its ceiling");

    const auto [quietCount, quietPeak] = synthesizeTone(200, 1, mean, 0.25f);
    near(quietPeak, 0.25 * peak, 1e-6, "The volume must scale the output amplitude");

    // A volume change during playback is ramped instead of stepping the waveform.
    EngineAudioSynthesis audio(dryAudioSettings());
    std::vector<float> chunk;
    for (int i = 0; i < 10'000; ++i) {
        chunk.push_back(static_cast<float>(101.325 + std::sin(2 * std::numbers::pi * 200 * i * 1e-5)));
    }
    std::vector<float> output = audio.synthesizeSamples(chunk, 1e-5);
    const float lastLoud = output.back();
    audio.setVolume(0);
    for (int repeat = 0; repeat < 10; ++repeat) {
        const auto& samples = audio.synthesizeSamples(chunk, 1e-5);
        output.insert(output.end(), samples.begin(), samples.end());
    }
    const std::size_t changeIndex = output.size() / 11;
    require(std::abs(output[changeIndex] - lastLoud) < 0.01 && std::abs(output.back()) < 1e-6,
            "The volume must fade to the new level without a click");
    bool rejected = false;
    try {
        audio.setVolume(1.5f);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && audio.getVolume() == 0, "Volumes outside [0, 1] must be rejected");

    rejected = false;
    try {
        EngineAudioSynthesis::Settings invalid = dryAudioSettings();
        invalid.compressorRatio = 0.5f;
        EngineAudioSynthesis invalidAudio(invalid);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "Invalid dynamics settings must be rejected");
}

// Feeds a phase-continuous 200 Hz tone of the given amplitude and returns the output samples.
std::vector<float> feedTone(EngineAudioSynthesis& audio, double amplitude_kPa, double duration_s, std::size_t& step) {
    const double dt = 1e-5;
    std::vector<float> chunk;
    std::vector<float> output;
    for (std::size_t i = 0; i < static_cast<std::size_t>(duration_s / dt + 0.5); ++i, ++step) {
        chunk.push_back(static_cast<float>(101.325 + amplitude_kPa * std::sin(2 * std::numbers::pi * 200 * step * dt)));
        if (chunk.size() == 1'000) {
            const auto& samples = audio.synthesizeSamples(chunk, dt);
            output.insert(output.end(), samples.begin(), samples.end());
            chunk.clear();
        }
    }
    return output;
}

double rmsOfTail(const std::vector<float>& samples, std::size_t count) {
    double energy = 0;
    for (std::size_t i = samples.size() - count; i < samples.size(); ++i) {
        energy += static_cast<double>(samples[i]) * samples[i];
    }
    return std::sqrt(energy / static_cast<double>(count));
}

void audioLimiterLowersGainAheadOfPeaks() {
    EngineAudioSynthesis::Settings settings = dryAudioSettings();
    const double ceiling = std::pow(10.0, settings.limiterCeiling_dBFS / 20);
    EngineAudioSynthesis audio(settings);
    std::size_t step = 0;
    feedTone(audio, 1, 0.1, step);
    // A sudden 100 times louder tone, far above the ceiling
    const auto output = feedTone(audio, 100, 0.2, step);
    double peak = 0;
    std::size_t run = 0;
    std::size_t longestRun = 0;
    for (const float sample : output) {
        const double magnitude = std::abs(static_cast<double>(sample));
        peak = std::max(peak, magnitude);
        run = magnitude >= ceiling - 1e-6 ? run + 1 : 0;
        longestRun = std::max(longestRun, run);
    }
    require(peak <= ceiling + 1e-6, "The limiter must keep every sample below its ceiling");
    require(peak > 0.9 * ceiling, "The limiter must not turn the level down far below its ceiling");
    require(longestRun <= 2, "The limiter must lower the gain ahead of a peak instead of flattening it");
}

void audioCompressorRidesTheLoudnessSlowly() {
    EngineAudioSynthesis::Settings settings = dryAudioSettings();
    settings.gain_per_kPa = 0.3f;
    settings.enableCompressor = true;
    settings.compressorThreshold_dBFS = -30;
    settings.compressorRatio = 4;
    settings.compressorKnee_dB = 0;
    settings.compressorMakeup_dB = 0;
    EngineAudioSynthesis audio(settings);
    std::size_t step = 0;

    const double quietRms = rmsOfTail(feedTone(audio, 0.1, 1, step), 24'000);
    require(audio.getCompressorGainReduction_dB() == 0, "A level below the threshold must not be compressed");

    feedTone(audio, 1, 0.01, step);
    const double earlyReduction = audio.getCompressorGainReduction_dB();
    const double loudRms = rmsOfTail(feedTone(audio, 1, 1, step), 24'000);
    const double steadyReduction = audio.getCompressorGainReduction_dB();
    // 20 dB louder input, about 16.5 dB over the threshold: 4:1 leaves about 4 dB of it.
    near(steadyReduction, -16.5 * 0.75, 0.5, "The compressor must follow its ratio above the threshold");
    require(loudRms / quietRms > 1 && loudRms / quietRms < 3.5, "The compressor must reduce the loudness step");
    require(earlyReduction > 0.25 * steadyReduction, "A slow attack must let the first transient through");

    feedTone(audio, 0.1, 0.2, step);
    require(audio.getCompressorGainReduction_dB() < 0.5 * steadyReduction,
            "A slow release must hold most of the gain reduction after the level drops");
}

void audioAtmosphereLeavesDecayingTail() {
    const auto impulseResponse = [](bool atmosphere) {
        EngineAudioSynthesis::Settings settings = dryAudioSettings();
        settings.gain_per_kPa = 0.3f;
        settings.enableAtmosphere = atmosphere;
        EngineAudioSynthesis audio(settings);
        std::vector<float> pressure(450'000, 101.325f);
        std::fill_n(pressure.begin(), 10, 102.325f);  // small enough to stay below the limiter
        std::vector<float> output;
        for (std::size_t i = 0; i < pressure.size(); i += 1'000) {
            const std::vector<float> chunk(pressure.begin() + i, pressure.begin() + i + 1'000);
            const auto& samples = audio.synthesizeSamples(chunk, 1e-5);
            output.insert(output.end(), samples.begin(), samples.end());
        }
        return output;
    };
    const auto energy = [](const std::vector<float>& samples, double from_s, double to_s) {
        double sum = 0;
        for (std::size_t i = static_cast<std::size_t>(from_s * 48'000); i < static_cast<std::size_t>(to_s * 48'000); ++i) {
            sum += static_cast<double>(samples[i]) * samples[i];
        }
        return sum;
    };
    const auto dry = impulseResponse(false);
    const auto outdoor = impulseResponse(true);
    const double echoes = energy(outdoor, 0.1, 0.8);
    require(echoes > 100 * energy(dry, 0.1, 0.8) + 1e-12, "The surroundings must return echoes of a pulse");
    require(energy(outdoor, 4.0, 4.4) < 0.01 * echoes, "The echoes and the scattered tail must die away");
}

void propellerSoundFollowsBladesAndSlipstream() {
    constexpr double rate = 48'000;
    // RMS over `duration_s` after settling, and the amplitude of the blade passing tone in it.
    const auto measure = [&](PropellerSound& sound, double rpm, double power_W, double duration_s) {
        sound.setOperatingPoint(rpm, power_W);
        for (int i = 0; i < 0.3 * rate; ++i) {
            sound.process();
        }
        const double frequency_Hz = rpm / 60 * sound.getSettings().bladeCount;
        double energy = 0, inPhase = 0, quadrature = 0;
        const auto count = static_cast<std::size_t>(duration_s * rate);
        for (std::size_t i = 0; i < count; ++i) {
            const double sample = sound.process();
            const double angle = 2 * std::numbers::pi * frequency_Hz * double(i) / rate;
            energy += sample * sample;
            inPhase += sample * std::cos(angle);
            quadrature += sample * std::sin(angle);
        }
        const double n = double(count);
        return std::pair{std::sqrt(energy / n), 2 * std::hypot(inPhase, quadrature) / n};
    };

    PropellerSound tips({}, rate);
    tips.setPropwashEnabled(false);
    near(measure(tips, 0, 0, 0.2).first, 0, 1e-12, "A standing propeller must be silent");
    const auto [slowRms, slowTone] = measure(tips, 1200, 0, 1);
    const auto [fastRms, fastTone] = measure(tips, 2400, 0, 1);
    near(tips.getBladePassingFrequency_Hz(), 2400.0 / 60 * tips.getSettings().bladeCount, 1e-3,
         "The blades pass once per blade and revolution");
    near(fastRms / slowRms, 8, 1.2, "The tip sound pressure must grow with the cube of the tip Mach number");
    require(fastTone > 0.2 * fastRms, "The tip sound must carry the blade passing tone");

    PropellerSound wash({}, rate);
    wash.setTipVortexEnabled(false);
    require(measure(wash, 2000, 0, 0.2).first < 1e-12, "An unloaded propeller must not blow a slipstream");
    const double rms100 = measure(wash, 2000, 100e3, 2).first;
    near(wash.getSlipstreamSpeed_m_s(), 24.33, 0.05, "Momentum theory: v = cbrt(P / (2 rho A))");
    const double rms200 = measure(wash, 2000, 200e3, 2).first;
    near(rms200 / rms100, std::pow(2.0, 4.0 / 3), 0.5, "The propwash pressure must grow with the fourth power of v");

    // Switching off fades out without a click; then the propeller is silent.
    wash.setPropwashEnabled(false);
    double previous = wash.process();
    double largestStep = 0;
    for (int i = 0; i < 0.5 * rate; ++i) {
        const double sample = wash.process();
        largestStep = std::max(largestStep, std::abs(sample - previous));
        previous = sample;
    }
    require(std::abs(previous) < 1e-9, "A switched off propeller sound must fall silent");
    require(largestStep < 4 * rms200, "Switching the propeller sound off must fade instead of clicking");

    // In the synthesizer the propeller is heard on top of the exhaust, and switches on any thread.
    EngineAudioSynthesis::Settings settings = dryAudioSettings();
    settings.enablePropeller = true;
    EngineAudioSynthesis audio(settings);
    audio.setPropellerOperatingPoint(2400, 100e3);
    const std::vector<float> calm(20'000, 101.325f);
    audio.synthesizeSamples(calm, 1e-5);
    std::vector<float> heard = audio.synthesizeSamples(calm, 1e-5);
    require(rmsOfTail(heard, heard.size()) > 0.01, "The synthesizer must play the propeller sound");
    audio.setTipVortexSoundEnabled(false);
    audio.setPropwashSoundEnabled(false);
    audio.synthesizeSamples(calm, 1e-5);
    heard = audio.synthesizeSamples(calm, 1e-5);
    require(!audio.isTipVortexSoundEnabled() && !audio.isPropwashSoundEnabled()
            && rmsOfTail(heard, heard.size()) < 1e-6, "Both propeller sounds must switch off");

    bool rejected = false;
    try {
        PropellerSound invalid({.bladeCount = 0}, rate);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "A propeller without blades must be rejected");
}

void atmosphericPropagationModelsOutdoorPaths() {
    near(1000 * AtmosphericPropagation::airAbsorption_dB_m(1000, 293.15, 70, 101.325), 4.98, 0.1,
         "Air absorption at 1 kHz must match ISO 9613-1");
    near(1000 * AtmosphericPropagation::airAbsorption_dB_m(4000, 293.15, 70, 101.325), 22.9, 0.5,
         "Air absorption at 4 kHz must match ISO 9613-1");
    near(AtmosphericPropagation::speedOfSound(293.15), 343.3, 0.5, "Speed of sound at 20 degrees Celsius");

    constexpr double rate = 48'000;
    const auto impulseResponse = [&](const AtmosphericPropagation::Settings& settings, std::size_t length) {
        AtmosphericPropagation atmosphere(settings, rate);
        std::vector<double> response(length);
        for (std::size_t i = 0; i < length; ++i) {
            response[i] = atmosphere.process(i == 0 ? 1.0 : 0.0);
        }
        return response;
    };

    // A single clean wall: its echo arrives at the extra path length over the speed of sound.
    AtmosphericPropagation::Settings wall;
    wall.turbulence = 0;
    wall.scatteringLevel = 0;
    wall.reflectors = {{-20, 35, 0.8f, 0, 0}};
    const double echoDelay = AtmosphericPropagation(wall, rate).getEchoDelay_s(wall.reflectors[0]) * rate;
    const auto response = impulseResponse(wall, static_cast<std::size_t>(echoDelay) + 2'000);
    std::size_t peak = 1'000;
    for (std::size_t i = 1'000; i < response.size(); ++i) {
        if (std::abs(response[i]) > std::abs(response[peak])) {
            peak = i;
        }
    }
    require(std::abs(double(peak) - echoDelay) < 3, "The wall echo must arrive after its extra travel time");

    // The ground reflection interferes with the direct sound shortly after it.
    auto noGround = wall;
    noGround.groundReflectivity = 0;
    const auto withoutGround = impulseResponse(noGround, 200);
    const std::size_t groundDelay =
        static_cast<std::size_t>(std::lround(AtmosphericPropagation(wall, rate).getGroundReflectionDelay_s() * rate));
    require(std::abs(response[groundDelay + 1]) > 0.05 * response[0]
                && std::abs(withoutGround[groundDelay + 1]) < 1e-6 * withoutGround[0],
            "The ground reflection must follow the direct sound");

    // Default airfield with wind: the RMS level is the crossfade of direct and returned sound, and stays finite.
    AtmosphericPropagation airfield({}, rate);
    std::uint32_t seed = 12345;
    double inputEnergy = 0;
    double outputEnergy = 0;
    for (std::size_t i = 0; i < 8 * std::size_t(rate); ++i) {
        seed = seed * 1664525u + 1013904223u;
        const double noise = double(seed >> 8) / double(1u << 24) - 0.5;
        const double output = airfield.process(noise);
        require(std::isfinite(output), "Atmospheric propagation must stay finite");
        if (i > 2 * std::size_t(rate)) {
            inputEnergy += noise * noise;
            outputEnergy += output * output;
        }
    }
    near(std::sqrt(outputEnergy / inputEnergy), std::sqrt(0.6 * 0.6 + 0.4 * 0.4), 0.15,
         "A 40 % wet mix must keep the loudness of uncorrelated direct and returned sound");

    bool rejected = false;
    try {
        AtmosphericPropagation::Settings invalid;
        invalid.relativeHumidity_percent = 120;
        AtmosphericPropagation(invalid, rate);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "Invalid atmospheric settings must be rejected");
}

void pistonMassLoadsTheCrankshaftAndBlock() {
    constexpr double dt = 1e-4;
    constexpr double area_m2 = 0.01;
    constexpr double stroke_m = 0.1;
    constexpr double clearance_m3 = 0.001;
    constexpr double shaftInertia = 0.1;
    constexpr double slope = 0.05;       // crank radius at 90 degrees
    const double curvature = -slope * slope / std::sqrt(0.2 * 0.2 - slope * slope);
    for (const double pistonMass : {0.0, 2.0}) {
        for (const double startSpeed : {0.0, 40.0}) {
            CombustionEngine<double> engine(std::size_t(0));
            const auto chamber = engine.addPipeComponent(PipeComponent<double>{});
            auto& crankshaft = engine.addCrankshaft(shaftInertia);
            crankshaft.setAngle_rad(std::numbers::pi / 2);
            crankshaft.setSpeed_rad_s(startSpeed);
            engine.addEngineBlock({20, {1, 2, 2}});
            auto& cylinder = engine.addCylinder(chamber, stroke_m, area_m2, clearance_m3,
                                                std::nullopt, 0, pistonMass);
            engine.connectPiston(cylinder, 0, 2, std::numbers::pi / 4, 0.2);
            if (startSpeed == 0) {
                auto& pipe = engine.getPipeComponent(chamber);
                pipe.setComposition(FuelComposition<double>::createEnvironmentAir(
                    Constants::roomTemperature_Kelvin, pipe.getVolume_m3()));
            }
            engine.evolveState(dt);
            const double acceleration = (crankshaft.getSpeed_rad_s() - startSpeed) / dt;
            const double pistonAcceleration = slope * acceleration + curvature * startSpeed * startSpeed;
            near(shaftInertia * acceleration,
                 slope * (cylinder.getPistonForce_N() - pistonMass * pistonAcceleration), 1e-8,
                 "Shaft torque must include pressure and the piston acceleration required by the linkage");
            const auto pose = engine.getEngineBlockPose().value();
            require(pose.orientation_rad[0] * acceleration < 0 || acceleration == 0,
                    "The engine block must roll opposite to crankshaft acceleration");
            if (pistonMass > 0) {
                require(pose.position_m[1] * pistonAcceleration > 0 && pose.position_m[2] * pistonAcceleration > 0,
                        "A banked piston must shake the mount laterally and vertically");
                require(pose.orientation_rad[1] * pistonAcceleration < 0
                            && pose.orientation_rad[2] * pistonAcceleration > 0,
                        "An off-center piston must also rock the block in pitch and yaw");
            } else {
                require(pose.position_m == std::array<double, 3>{},
                        "Pressure alone must not translate the assembly with a massless piston");
            }
        }
    }
}

void engineSceneTracksIndependentExhaustBanks() {
    CombustionEngine<double> engine(std::size_t(0));
    auto gas = gasMixture<100>(400);
    auto inert = gas;
    inert.inertGasFraction += inert.gasFuelFraction;
    inert.gasFuelFraction = 0;
    const auto hotBank = engine.addPipeComponent(PipeComponent<double>(gas, 620, 0.0002));
    const auto coldBank = engine.addPipeComponent(PipeComponent<double>(inert, 310, 0.0002));
    FuelComposition<double> vacuum;
    vacuum.octaneRating = gas.octaneRating;
    const auto room = engine.addPipeComponent(PipeComponent<double>(vacuum));
    engine.connecttPipeComponents(hotBank, room, 1e-6);
    engine.connecttPipeComponents(coldBank, room, 0);
    engine.addCrankshaft(1);
    engine.addEngineBlock({20, {1, 2, 2}});
    engine.addDriveshaft(1).setSpeed_rad_s(10);
    engine.getPipeComponent(hotBank).setSpark(true);
    constexpr double dt = 0.0001;
    engine.evolveState(dt);
    const auto state = engine.getEngineSceneState({hotBank, coldBank}, {0, 1});
    const auto& hot = state.exhaust[0];
    const auto& cold = state.exhaust[1];
    near(state.propellerAngle_rad, 10 * dt, 1e-12, "The scene must read the real output shaft angle");
    near(hot.wallTemperature_K, 620, 0, "Bank A must expose its own wall temperature");
    near(cold.wallTemperature_K, 310, 0, "Bank B must expose its own wall temperature");
    near(hot.burnedFuel_kg, (gas.mass_kg - hot.dischargedMass_kg) * 0.05 * -std::expm1(-dt / 0.002),
         1e-12, "Exhaust combustion telemetry must count fuel burned, not fuel lost through the outlet");
    require(hot.dischargedMass_kg > 0 && hot.exhaustFraction > 0,
            "The burning bank must report exhaust products and outward flow");
    require(cold.burnedFuel_kg == 0 && cold.dischargedMass_kg == 0 && cold.exhaustFraction == 0,
            "The inert bank must not report a flame or a plume");
}

void engineBlockMountSettlesAndFactoryV8Moves() {
    CombustionEngine<double> engine(std::size_t(0));
    auto& crankshaft = engine.addCrankshaft(0.5);
    engine.addEngineBlock({20, {1, 2, 2}});
    crankshaft.applyTorque_Nm(400);
    engine.evolveState(0.01);
    const double initialRoll = engine.getEngineBlockPose().value().orientation_rad[0];
    require(initialRoll < -0.01, "Accelerating the crankshaft must visibly deflect its mounts");
    for (int step = 0; step < 1000; ++step) {
        engine.evolveState(0.001);
    }
    near(engine.getEngineBlockPose().value().orientation_rad[0], 0, 1e-6,
         "The damped mounts must settle after the acceleration ends");
    crankshaft.applyTorque_Nm(-400);
    engine.evolveState(0.01);
    require(engine.getEngineBlockPose().value().orientation_rad[0] > 0.01,
            "Braking the crankshaft must reverse the direction of engine roll");

    auto v8 = createV8AircraftEngine<float>();
    v8.setStarterEngaged(true);
    for (int step = 0; step < 1000; ++step) {
        v8.evolveState(1e-5f);
    }
    const auto pose = v8.getEngineBlockPose().value();
    require(std::abs(pose.orientation_rad[0]) > 1e-4f
                && (std::abs(pose.orientation_rad[1]) + std::abs(pose.orientation_rad[2])) > 1e-6f,
            "The factory V8 must produce roll and a piston-induced rocking moment when cranked");
}

void transmissionLocksDriveshaftToCrankshaft() {
    CombustionEngine<double> engine;
    engine.addCrankshaft(0.01).setSpeed_rad_s(300);
    auto& driveshaft = engine.addDriveshaft(0.04, 0, 2);
    engine.evolveState(1e-4);
    require(engine.getCranckshaftSpeed_rad_s() == 300 && engine.getDriveshaftSpeed_rad_s() == 0,
            "A disengaged clutch must leave both shafts independent");

    engine.setClutchEngaged(true);
    near(engine.getCranckshaftSpeed_rad_s(), 150, 1e-12,
         "Engaging must conserve angular momentum with the driveshaft inertia reflected by ratio^2");
    near(engine.getDriveshaftSpeed_rad_s(), 75, 1e-12, "The driveshaft must turn at crank speed / ratio");

    engine.applyDriveshaftTorque_Nm(-1);
    engine.evolveState(1e-4);
    near(engine.getCranckshaftSpeed_rad_s(), 150 - 1e-4 * 0.5 / 0.02, 1e-12,
         "A driveshaft load must reach the crankshaft divided by the ratio, against the combined inertia");

    const double startAngle = driveshaft.getAngle_rad();
    for (int i = 0; i < 1000; ++i) {
        engine.evolveState(1e-4);
    }
    near(engine.getDriveshaftSpeed_rad_s(), engine.getCranckshaftSpeed_rad_s() / 2, 1e-12,
         "The connected driveshaft must follow the crankshaft");
    const double travelled = std::remainder(driveshaft.getAngle_rad() - startAngle, 2 * std::numbers::pi);
    near(travelled, std::remainder(0.1 * engine.getDriveshaftSpeed_rad_s(), 2 * std::numbers::pi), 1e-6,
         "The driveshaft angle must advance continuously across crank angle wraps");

    engine.setClutchEngaged(false);
    const double shaftSpeed = engine.getDriveshaftSpeed_rad_s();
    engine.applyDriveshaftTorque_Nm(-1);
    engine.evolveState(1e-4);
    near(engine.getDriveshaftSpeed_rad_s(), shaftSpeed - 1e-4 / 0.04, 1e-12,
         "A disengaged driveshaft must carry its own load");
}

void sparkplugWindowWrapsAroundFullTurn() {
    const double degree = std::numbers::pi / 180;
    Crankshaft<double> crankshaft;
    SparkplugConnection<double> sparkplug(350 * degree, 30 * degree);
    sparkplug.setCrankshaft(&crankshaft);
    const auto firesAt = [&](double angle) {
        sparkplug.applyCrankshaftAngle_rad(angle * degree);
        return sparkplug.isFiring();
    };
    require(firesAt(355) && firesAt(5) && firesAt(-5) && firesAt(365),
            "The firing window must continue across the 2*pi wrap");
    require(!firesAt(340) && !firesAt(25) && !firesAt(-15),
            "The spark plug must not fire outside its window");
}

void magnetoSuppliesOneSparkPerPulse() {
    const double degree = std::numbers::pi / 180;
    Crankshaft<double> crankshaft;
    crankshaft.setSpeed_rad_s(300);
    Magneto<double> magneto(350 * degree, 30 * degree, 20000, 36);
    magneto.setCrankshaft(&crankshaft);
    magneto.applyCrankshaftAngle_rad(340 * degree);
    require(magneto.getVoltage() == 0, "The magneto must not supply voltage before the breaker opens");
    magneto.applyCrankshaftAngle_rad(-5 * degree);
    near(magneto.getVoltage(), 20000 * 300 / std::hypot(300.0, 36.0), 1e-9,
         "The pulse voltage must follow the coil's speed response, also across the 2*pi wrap");

    auto pipe = PipeFactory::createCylinder<double>(0.0001);
    SparkplugConnection<double> sparkplug(350 * degree, 30 * degree);
    sparkplug.setCylinderPipeComponent(&pipe);
    sparkplug.setMagneto(&magneto);
    sparkplug.applyCrankshaftAngle_rad(-5 * degree);
    pipe.evolve(1e-4);
    require(pipe.getComposition().exhaustGasFraction > 0 && magneto.getVoltage() == 0,
            "A sufficient pulse must jump the gap, ignite the charge and discharge the magneto");
    magneto.applyCrankshaftAngle_rad(5 * degree);
    require(magneto.getVoltage() == 0, "A discharged magneto must stay empty for the rest of its pulse");
    magneto.applyCrankshaftAngle_rad(90 * degree);
    magneto.applyCrankshaftAngle_rad(355 * degree);
    require(magneto.getVoltage() > 8000, "The magneto must recharge for the next revolution");

    crankshaft.setSpeed_rad_s(10);
    magneto.applyCrankshaftAngle_rad(90 * degree);
    magneto.applyCrankshaftAngle_rad(355 * degree);
    auto coldPipe = PipeFactory::createCylinder<double>(0.0001);
    sparkplug.setCylinderPipeComponent(&coldPipe);
    sparkplug.applyCrankshaftAngle_rad(355 * degree);
    coldPipe.evolve(1e-4);
    require(magneto.getVoltage() > 0 && magneto.getVoltage() < 8000
            && coldPipe.getComposition().exhaustGasFraction == 0,
            "Below the jump voltage at slow cranking the plug must not spark");

    near(magneto.getDragTorque_Nm(36), -0.05, 1e-15, "The magneto drag must peak at the corner speed");
    near(magneto.getDragTorque_Nm(-36), 0.05, 1e-15, "The magneto drag must oppose reverse rotation");
    require(std::abs(magneto.getDragTorque_Nm(360)) < 0.05 && magneto.getDragTorque_Nm(0) == 0,
            "The coil inductance must limit the drag at high speed");
    CombustionEngine<double> engine;
    engine.addCrankshaft(0.01).setSpeed_rad_s(36);
    engine.addMagneto(0, 20 * degree).setEnabled(false);
    engine.evolveState(1e-4);
    near(engine.getCranckshaftSpeed_rad_s(), 36 - 0.05 * 1e-4 / 0.01, 1e-12,
         "Even a disabled magneto must brake the crankshaft during the force phase");
}

void camValveFollowsFourStrokeCycle() {
    const double pi = std::numbers::pi;
    const double diameter = 0.03;
    const double lift = 0.005;
    CombustionEngine<double> engine;
    engine.addCrankshaft(0.01).setSpeed_rad_s(100);
    engine.connecttPipeComponents(0, 1, 1.0);
    auto& valve = engine.addValve(0, diameter, lift, 0, pi);
    auto& connection = engine.getGasConnection(0);
    near(connection.getOpeningArea_m2(), 0, 0, "A valve at its opening angle must start closed");

    const double peakArea = pi * diameter * lift;
    for (int quarter = 1; quarter <= 8; ++quarter) {
        valve.applyCrankshaftAngle_rad(std::fmod(quarter * pi / 2, 2 * pi));
        if (quarter % 2 == 1) {
            near(connection.getOpeningArea_m2(), quarter == 1 ? peakArea : 0, 1e-15,
                 "A four-stroke valve must open only in the first of its two crank turns");
        }
    }
    valve.applyCrankshaftAngle_rad(pi / 2);
    near(connection.getOpeningArea_m2(), peakArea, 1e-15, "The valve must reopen after a full cam turn");

    ValveConnection<double> wide(diameter, diameter, 0, pi, 0, 1);
    wide.applyCrankshaftAngle_rad(pi / 2);
    near(wide.getFlowArea_m2(), 0.25 * pi * diameter * diameter, 1e-15,
         "High lift must be limited by the valve throat area");

    for (int i = 0; i < 100; ++i) {
        engine.evolveState(1e-4);
    }
    const double s = std::sin(engine.getCrankshaft()->getAngle_rad());
    near(connection.getOpeningArea_m2(), pi * diameter * lift * s * s, 1e-12,
         "The crankshaft must drive the valve while the engine evolves");
}

void pipeWallExchangesHeatWithGasAndSurroundings() {
    auto hotAir = gasMixture<95>(900);
    hotAir.gasFuelFraction = 0;
    hotAir.inertGasFraction = 0.78;

    PipeComponent<double> fixedWall(hotAir, 300, 0.001);
    fixedWall.evolve(1e-3);
    require(fixedWall.getWallTemperature_Kelvin() == 300 && fixedWall.getTemperature_Kelvin() < 900,
            "By default the wall is an ideal reservoir at constant temperature");

    PipeComponent<double> pipe(hotAir, 300, 0.001);
    pipe.setWallThermalProperties(2.0);
    const double gasEnergy = pipe.getComposition().getInternalEnergy_J();
    for (int step = 0; step < 100; ++step) {
        pipe.evolve(1e-4, 50);
    }
    const double wallGain = 2.0 * (pipe.getWallTemperature_Kelvin() - 300);
    require(wallGain > 0, "Hot gas must heat the wall");
    near(pipe.getComposition().getInternalEnergy_J() + wallGain, gasEnergy, 1e-9,
         "Without external cooling the gas and wall energy must be conserved");

    // A wall much lighter than the gas with a very fast exchange: the coupled update must settle both at their
    // common temperature without the wall overshooting the gas, and still conserve energy exactly.
    PipeComponent<double> lightWall(hotAir, 300, 0.001);
    const double lightWallCapacity = 1e-6;
    lightWall.setWallThermalProperties(lightWallCapacity);
    const double lightGasEnergy = lightWall.getComposition().getInternalEnergy_J();
    lightWall.evolve(1e-2, 1000);
    require(lightWall.getWallTemperature_Kelvin() <= lightWall.getTemperature_Kelvin() + 1e-6,
            "A wall lighter than the gas must not overshoot the gas temperature");
    near(lightWall.getComposition().getInternalEnergy_J()
             + lightWallCapacity * (lightWall.getWallTemperature_Kelvin() - 300),
         lightGasEnergy, 1e-9, "A light wall must not create or destroy energy");

    PipeComponent<double> cooling(hotAir, 500, 0.001);
    cooling.setWallThermalProperties(100, 40, 300);
    cooling.evolve(1, 0);
    near(cooling.getWallTemperature_Kelvin(), 300 + 200 * std::exp(-40 / 100.0), 1e-9,
         "The wall must relax exactly towards the external temperature");
    bool rejected = false;
    try {
        cooling.setWallThermalProperties(-1);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "A negative wall heat capacity must be rejected");

    auto engine = createTwoStrokeEngine<double>({.initialSpeed_rad_s = 300});
    for (int step = 0; step < 20'000; ++step) {
        engine.evolveState(1e-5);
    }
    require(engine.getPipeComponent(TwoStrokePipe::exhaust).getWallTemperature_Kelvin()
                > Constants::roomTemperature_Kelvin,
            "Hot exhaust gas must warm the exhaust pipe of the running engine");
}
void v12AircraftEngineFiresInMerlinOrder() {
    V12AircraftEngineParameters<double> params;
    params.initialSpeed_rad_s = 250;
    auto engine = createV12AircraftEngine<double>(params);
    const double pi = std::numbers::pi;
    const double area = 0.25 * pi * params.bore_m * params.bore_m;
    const double clearance = area * params.stroke_m / (params.compressionRatio - 1);
    near(engine.getPipeComponent(V12Pipe::cylinder(0)).getVolume_m3(), clearance, 1e-12,
         "Cylinder A1 must start at its firing top dead centre");
    require(engine.getGasConnection(V12Connection::intakeValve(0)).getOpeningArea_m2() == 0
                && engine.getGasConnection(V12Connection::exhaustValve(0)).getOpeningArea_m2() == 0,
            "Both valves of A1 must be closed at its firing top dead centre");
    for (std::size_t i = 0; i < V12Pipe::cylinderCount; ++i) {
        near(engine.getPipeComponent(V12Pipe::cylinder(i)).getPressure_kPa(), PipeFactory::ambientPressure_kPa<double>(),
             1e-9, "Every cylinder must start full of charge at ambient pressure");
    }

    const double dt = 1e-5;
    for (int step = 0; step < 6'000; ++step) {
        engine.evolveState(dt);
    }
    std::array<double, V12Pipe::cylinderCount> peakPressure{};
    std::array<double, V12Pipe::cylinderCount> peakAngle{};
    for (double angle = 0; angle < 4 * pi; angle += engine.getCranckshaftSpeed_rad_s() * dt) {
        engine.evolveState(dt);
        for (std::size_t i = 0; i < V12Pipe::cylinderCount; ++i) {
            const double pressure = engine.getPipeComponent(V12Pipe::cylinder(i)).getPressure_kPa();
            if (pressure > peakPressure[i]) {
                peakPressure[i] = pressure;
                peakAngle[i] = angle;
            }
        }
    }
    for (double pressure : peakPressure) {
        require(pressure > 2000, "Every cylinder must fire once per 720 degrees");
    }
    // 1A 6B 4A 3B 2A 5B 6A 1B 3A 4B 5A 2B; cylinders 0-5 are A1-A6 and 6-11 are B1-B6.
    const std::array<std::size_t, 12> firingOrder{0, 11, 3, 8, 1, 10, 5, 6, 2, 9, 4, 7};
    std::array<std::size_t, 12> observed{};
    std::iota(observed.begin(), observed.end(), std::size_t(0));
    std::sort(observed.begin(), observed.end(), [&](auto a, auto b) { return peakAngle[a] < peakAngle[b]; });
    const auto first = std::find(firingOrder.begin(), firingOrder.end(), observed[0]) - firingOrder.begin();
    for (std::size_t k = 0; k < 12; ++k) {
        require(observed[k] == firingOrder[(first + k) % 12], "The cylinders must fire in the Merlin firing order");
        if (k > 0) {
            near(peakAngle[observed[k]] - peakAngle[observed[k - 1]], pi / 3, pi / 18,
                 "The V12 must fire evenly every 60 degrees");
        }
    }
    require(engine.getPipeComponent(V12Pipe::exhaustBankA).getComposition().exhaustGasFraction > 0
                && engine.getPipeComponent(V12Pipe::exhaustBankB).getComposition().exhaustGasFraction > 0,
            "Both banks must exhaust burned gas");
    require(engine.isClutchEngaged() && engine.getDriveshaftRPM() > 0,
            "The propeller must turn through the reduction gear");
}

void v8AircraftEngineFiresInOrder() {
    V8AircraftEngineParameters<double> params;
    auto engine = createV8AircraftEngine<double>(params);
    const double pi = std::numbers::pi;
    const double area = 0.25 * pi * params.bore_m * params.bore_m;
    const double swept = area * params.stroke_m;
    const double clearance = swept / (params.compressionRatio - 1);
    near(engine.getPipeComponent(V8Pipe::cylinder(0)).getVolume_m3(), clearance, 1e-12,
         "Cylinder A1 must start at its firing top dead centre");
    require(engine.getGasConnection(V8Connection::intakeValve(0)).getOpeningArea_m2() == 0
                && engine.getGasConnection(V8Connection::exhaustValve(0)).getOpeningArea_m2() == 0,
            "Both valves of A1 must be closed at its firing top dead centre");
    for (std::size_t i = 0; i < V8Pipe::cylinderCount; ++i) {
        near(engine.getPipeComponent(V8Pipe::cylinder(i)).getPressure_kPa(),
             PipeFactory::ambientPressure_kPa<double>(), 1e-9,
             "Every V8 cylinder must start full of charge at ambient pressure");
    }

    // Dual ignition: the right magneto alone must fire every cylinder once per cycle.
    engine.setMagnetoEnabled(0, false);
    constexpr double dt = 1e-5;
    double crankAngle = 0;
    std::array<double, V8Pipe::cylinderCount> peakPressure{};
    std::array<double, V8Pipe::cylinderCount> peakAngle{};
    for (std::size_t step = 0; step < 100'000 && crankAngle < 4 * pi; ++step) {
        if (step < 30'000) {
            engine.applyCrankShaftTorque_Nm(1500);
        }
        engine.evolveState(dt);
        crankAngle += engine.getCranckshaftSpeed_rad_s() * dt;
        for (std::size_t i = 0; i < V8Pipe::cylinderCount; ++i) {
            const double pressure = engine.getPipeComponent(V8Pipe::cylinder(i)).getPressure_kPa();
            if (pressure > peakPressure[i]) {
                peakPressure[i] = pressure;
                peakAngle[i] = crankAngle;
            }
        }
    }
    for (double pressure : peakPressure) {
        require(pressure > 2000, "Every V8 cylinder must fire during a 720-degree cycle");
    }
    const std::array<std::size_t, 8> firingOrder{0, 7, 5, 1, 6, 2, 3, 4};
    std::array<std::size_t, 8> observed{};
    std::iota(observed.begin(), observed.end(), std::size_t(0));
    std::sort(observed.begin(), observed.end(), [&](auto a, auto b) { return peakAngle[a] < peakAngle[b]; });
    const auto first = std::find(firingOrder.begin(), firingOrder.end(), observed[0]) - firingOrder.begin();
    for (std::size_t k = 0; k < firingOrder.size(); ++k) {
        require(observed[k] == firingOrder[(first + k) % firingOrder.size()],
                "The V8 cylinders must fire in order 1-8-4-3-6-5-7-2");
        if (k > 0) {
            near(peakAngle[observed[k]] - peakAngle[observed[k - 1]], pi / 2, pi / 12,
                 "The V8 must fire evenly every 90 degrees");
        }
    }
    require(engine.getPipeComponent(V8Pipe::exhaustBankA).getComposition().exhaustGasFraction > 0
                && engine.getPipeComponent(V8Pipe::exhaustBankB).getComposition().exhaustGasFraction > 0,
            "Both V8 banks must exhaust burned gas");
    require(engine.getMagnetoCount() == 2 && engine.isClutchEngaged() && engine.getDriveshaftRPM() > 0,
            "The V8 must have two distributor magnetos and a driven propeller");
}

void engineWorkThreadRunsInRealTimeAndStopsSafely() {
    const auto throwsLogicError = [](auto&& operation) {
        try {
            operation();
        } catch (const std::logic_error&) {
            return true;
        }
        return false;
    };

    // Recorded pressure is resampled to a fixed simulated period across variable step lengths.
    {
        auto engine = createTwoStrokeEngine<double>();
        engine.startPressureRecording({TwoStrokePipe::exhaust}, 1e-5);
        engine.evolveState(2.5e-5);
        engine.evolveState(0.5e-5);
        engine.evolveState(1e-5);
        std::vector<float> samples;
        require(engine.takeRecordedPressureSamples(samples) == 5 && samples.size() == 5
                    && engine.takeRecordedPressureSamples(samples) == 0,
                "Pressure samples must be taken every sample period of simulated time, including t = 0");
        near(engine.getSimulatedTime_s(), 4e-5, 1e-18, "Manual steps must advance the simulated time");
        engine.stopWorkThread();
    }

    auto engine = createTwoStrokeEngine<double>({.initialSpeed_rad_s = 300});
    require(!engine.isWorkThreadRunning(), "The work thread must only start on request");
    engine.setCrankshaftExternalTorque_Nm(0.5);
    engine.startWorkThread();
    require(engine.isWorkThreadRunning(), "The work thread must run after it is started");
    require(throwsLogicError([&] { engine.startWorkThread(); }), "A running work thread must not be started twice");
    require(throwsLogicError([&] { engine.addPipeComponent(PipeComponent<double>{}); })
                && throwsLogicError([&] { engine.getPipeComponent(TwoStrokePipe::cylinder); })
                && throwsLogicError([&] { engine.evolveState(1e-5); })
                && throwsLogicError([&] { auto moved = std::move(engine); }),
            "Assembly, references, manual steps and moves must be rejected while the work thread runs");

    // Getters from this thread must get through between the work thread's steps.
    const auto start = std::chrono::steady_clock::now();
    std::size_t reads = 0;
    while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(300)) {
        const auto cylinder = engine.getPipeComponentState(TwoStrokePipe::cylinder);
        require(std::isfinite(engine.getCranckshaftRPM()) && cylinder.getPressure_kPa() > 0,
                "Snapshots taken while running must be valid");
        engine.setMagnetoEnabled(0, true);
        ++reads;
    }
    engine.stopWorkThread();
    const double realTime_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    const double simulated_s = engine.getSimulatedTime_s();
    require(!engine.isWorkThreadRunning() && reads > 100,
            "The work thread must stop on request and must not starve other threads");
    require(simulated_s > 0.01 && simulated_s <= realTime_s + 0.05,
            "The work thread must advance the engine by the measured real time");
    require(engine.getPipeComponent(TwoStrokePipe::cylinder).getPressure_kPa() > 0,
            "References must be available again after the work thread stopped");
    auto moved = std::move(engine);
    near(moved.getSimulatedTime_s(), simulated_s, 0, "A stopped engine must be movable");

    // A failing simulation stops the thread and reports its error once to stopWorkThread.
    moved.startWorkThread();
    moved.setCrankshaftExternalTorque_Nm(std::numeric_limits<double>::max());
    while (moved.isWorkThreadRunning()) {
        std::this_thread::yield();
    }
    bool reported = false;
    try {
        moved.stopWorkThread();
    } catch (const std::exception&) {
        reported = true;
    }
    moved.stopWorkThread();
    require(reported, "A simulation error must be rethrown by stopWorkThread exactly once");
}

void throttleAndMixtureControlTheV8Intake() {
    const auto throwsLogicError = [](auto&& operation) {
        try {
            operation();
        } catch (const std::logic_error&) {
            return true;
        }
        return false;
    };
    auto twoStroke = createTwoStrokeEngine<double>();
    require(!twoStroke.hasThrottle() && !twoStroke.hasMixtureControl()
                && throwsLogicError([&] { twoStroke.setThrottle(0.5); })
                && throwsLogicError([&] { (void)twoStroke.getMixture(); }),
            "Engines without throttle or mixture control must reject these controls");

    V8AircraftEngineParameters<double> params;
    auto engine = createV8AircraftEngine<double>(params);
    require(engine.hasInjectionSystem() && engine.hasThrottle() && engine.hasMixtureControl(),
            "The V8 must be fed by its carburettor");
    const auto& carburettor = params.carburettor;
    const double fullArea =
        0.25 * std::numbers::pi * carburettor.throttleBoreDiameter_m * carburettor.throttleBoreDiameter_m;
    const auto throttleArea = [&] { return engine.getGasConnection(V8Connection::throttle).getOpeningArea_m2(); };
    near(throttleArea(), fullArea, fullArea * 1e-12, "Wide open throttle must open the full area");
    engine.setThrottle(0);
    near(throttleArea(), carburettor.idleThrottleOpening * fullArea, fullArea * 1e-12,
         "A closed throttle must rest on the idle stop");
    engine.setThrottle(0.5);
    near(throttleArea(), fullArea * (carburettor.idleThrottleOpening + (1 - carburettor.idleThrottleOpening) * 0.5),
         fullArea * 1e-12, "The throttle area must grow linearly with the throttle position");
    require(throwsLogicError([&] { engine.setThrottle(1.5); }), "Throttle positions outside [0, 1] must be rejected");
    require(throwsLogicError([&] { engine.configureThrottle(V8Connection::throttle, 0.002); }),
            "A carburetted engine must not accept a second throttle");

    // The main jet meters fuel in proportion to the mixture setting.
    const auto fuelAirRatio = [&] {
        const double fraction = engine.getMixtureFuelMassFraction();
        return fraction / (1 - fraction);
    };
    engine.setMixture(1);
    const double fullRichRatio = fuelAirRatio();
    require(fullRichRatio > 1 / 16.0 && fullRichRatio < 1 / 9.0, "Full rich must be a rich but burnable mixture");
    engine.setMixture(0.5);
    near(fuelAirRatio(), 0.5 * fullRichRatio, 1e-12, "The mixture setting must scale the metered fuel-air ratio");
    engine.setMixture(0);
    near(engine.getMixtureFuelMassFraction(), 0, 1e-15, "Idle cut-off must meter no fuel");
    engine.setMixture(params.mixture);

    // Run with a wide open and then a closed throttle: closing it must starve the manifold.
    const auto runFor = [&](double duration_s) {
        for (double t = 0; t < duration_s; t += 1e-5) {
            engine.evolveState(1e-5);
        }
    };
    const double tankBefore = engine.getFuelTank_kg() + engine.getFloatBowlFuel_kg();
    engine.setThrottle(1);
    engine.setStarterEngaged(true);
    runFor(0.3);
    engine.setStarterEngaged(false);
    const double massBefore = engine.getPipeConnectionTransferredMass_kg(V8Connection::throttle);
    const double fuelBefore = engine.getTotalFuelConsumed_kg();
    runFor(0.2);
    const double openFlow = engine.getPipeConnectionTransferredMass_kg(V8Connection::throttle) - massBefore;
    const double openFuel = engine.getTotalFuelConsumed_kg() - fuelBefore;
    const double openPressure = engine.getPipeComponent(V8Pipe::intake).getPressure_kPa();
    require(openFlow > 0, "Air must flow through the throttle into the manifold");
    near(openFuel / openFlow, fuelAirRatio(), 0.1 * fuelAirRatio(),
         "The carburettor must meter fuel in proportion to the air drawn through the throttle");
    near(engine.getFuelTank_kg() + engine.getFloatBowlFuel_kg(), tankBefore - engine.getTotalFuelConsumed_kg(), 1e-9,
         "Metered fuel must come out of the tank and the float bowl");
    engine.setThrottle(0);
    runFor(0.3);
    require(engine.getPipeComponent(V8Pipe::intake).getPressure_kPa() < openPressure - 10,
            "Closing the throttle must lower the manifold pressure");
}

void injectedLiquidFuelJoinsTheCharge() {
    auto air = FuelComposition<double>::createEnvironmentAir(300, 0.001);
    const double mass = air.mass_kg;
    auto charge = air;
    charge.addLiquidFuel(1e-4, 300, 95);
    near(charge.mass_kg, mass + 1e-4, 1e-15, "Injected fuel must add its mass");
    near(charge.liquidFuelFraction * charge.mass_kg, 1e-4, 1e-15, "Injected fuel must arrive as liquid");
    near(charge.getTemperature_Kelvin(), 300, 1e-9, "Fuel at the charge temperature must not change it (energy conservation)");
    auto cooled = air;
    cooled.addLiquidFuel(1e-4, 250, 95);
    require(cooled.getTemperature_Kelvin() < 300 && cooled.getTemperature_Kelvin() > 250,
            "Fuel and air must settle at a common temperature in between");

    bool rejected = false;
    try {
        charge.addLiquidFuel(1e-5, 290, 87);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "Fuel with a different octane rating must not mix into a fuelled charge");

    auto inlet = PipeFactory::createAirInlet<double>();
    rejected = false;
    try {
        inlet.injectLiquidFuel(1e-5, 290, 95);
    } catch (const std::logic_error&) {
        rejected = true;
    }
    require(rejected, "Fuel must not be injected into a fixed-state pipe");
}

CFD_simulation::Settings smallTestStandAirflow(std::size_t cells) {
    auto settings = test_stand::airflowSettings(2.1f, test_stand::makeEngineer(2.1f));
    settings.targetCellCount = cells;
    return settings;
}

PropellerAirflowCoupling::DiscLoads uniformDiscLoads(double time_s, float thrust_N) {
    PropellerAirflowCoupling::DiscLoads loads;
    loads.time_s = time_s;
    loads.hubX_m = test_stand::propellerHubX_m;
    loads.discRadius_m = 1.05f;
    constexpr int annuli = 8;
    float area = 0;
    for (int i = 0; i < annuli; ++i) {
        const float width = 0.85f * 1.05f / annuli;
        loads.radius_m.push_back(0.15f * 1.05f + (float(i) + 0.5f) * width);
        loads.width_m.push_back(width);
        area += 2 * std::numbers::pi_v<float> * loads.radius_m.back() * width;
    }
    for (int i = 0; i < annuli; ++i) {
        const float share = 2 * std::numbers::pi_v<float> * loads.radius_m[i] * loads.width_m[i] / area;
        loads.axialForce_N.push_back(-thrust_N * share);
        loads.tangentialForce_N.push_back(0.05f * thrust_N * share);
    }
    return loads;
}

void cfdActuatorDiscDrivesMomentumTheorySlipstream() {
    CFD_simulation airflow(smallTestStandAirflow(30000));
    constexpr float thrust_N = 1500;
    double time_s = 0;
    for (int step = 0; step < 150; ++step) {
        time_s += 0.02;
        airflow.step(uniformDiscLoads(time_s, thrust_N), 0.02f);
    }
    PropellerAirflowCoupling::DiscFlow flow;
    std::uint64_t version = 0;
    require(airflow.getCoupling()->readFlow(flow, version) && flow.axial_m_s.size() == 8,
            "CFD must publish the flow through every annulus");
    float meanAxial = 0;
    for (const float axial : flow.axial_m_s) {
        meanAxial += axial / 8;
    }
    // Momentum theory induced velocity at the disc: sqrt(T / (2 rho A)), about 11 m/s.
    const float area = std::numbers::pi_v<float> * (1.05f * 1.05f - 0.1575f * 0.1575f);
    const float momentum = std::sqrt(thrust_N / (2 * 1.225f * area));
    require(meanAxial < -0.5f * momentum && meanAxial > -1.6f * momentum,
            "CFD inflow through the disc must follow momentum theory");
    float meanSwirl = 0;
    for (const float swirl : flow.tangential_m_s) {
        meanSwirl += swirl / 8;
    }
    require(meanSwirl > 0, "Tangential disc forces must swirl the air with the blades");
    require(flow.blockForce_N[0] < 0, "The slipstream must push the engine block aft");
    require(airflow.getMaxDivergence_m_s() < 0.15f * momentum, "Projection must keep the airflow divergence free");
    const auto field = airflow.getField();
    require(field && !field->empty(), "CFD must publish its field");
    const auto wake = field->sampleVelocity({-0.6f, 0, 0.6f});
    require(wake[0] < -0.4f * momentum, "The slipstream must reach past the engine block");
    const auto ahead = field->sampleVelocity({test_stand::propellerHubX_m + 0.9f, 0, 2.0f});
    require(std::abs(ahead[0]) < 0.5f * momentum, "Air outside the disc must stay slower than the slipstream");
}

// Fresh, still air surrounds the domain: under a steady thrust the slipstream settles instead of re-ingesting
// its own momentum through the open faces.
void cfdOpenBoundariesDrawInStillAir() {
    auto settings = smallTestStandAirflow(20000);
    CFD_simulation airflow(settings);
    constexpr float thrust_N = 1500;
    const float area = std::numbers::pi_v<float> * (1.05f * 1.05f - 0.1575f * 0.1575f);
    const float momentum = std::sqrt(thrust_N / (2 * 1.225f * area));
    const auto meanDiscInflow = [&] {
        PropellerAirflowCoupling::DiscFlow flow;
        std::uint64_t version = 0;
        airflow.getCoupling()->readFlow(flow, version);
        float mean = 0;
        for (const float axial : flow.axial_m_s) {
            mean += axial / float(flow.axial_m_s.size());
        }
        return mean;
    };
    double time_s = 0;
    float settled = 0;
    for (int step = 1; step <= 600; ++step) {
        time_s += 0.02;
        airflow.step(uniformDiscLoads(time_s, thrust_N), 0.02f);
        if (step == 300) {
            settled = meanDiscInflow();
        }
    }
    const float late = meanDiscInflow();
    require(late < -0.5f * momentum && late > -1.6f * momentum && std::abs(late - settled) < 0.15f * momentum,
            "A steady disc load must settle at the momentum theory inflow");
    // Air entering through the upstream and side faces comes in from rest.
    const auto field = airflow.getField();
    float fastestInflow = 0;
    const float x = settings.domainMax_m[0] - 0.5f * field->cell_m;
    for (float y = -1.5f; y <= 1.5f; y += 0.25f) {
        for (float z = -1.0f; z <= 1.5f; z += 0.25f) {
            fastestInflow = std::max(fastestInflow, std::abs(field->sampleVelocity({x, y, z})[0]));
        }
    }
    require(fastestInflow < 0.4f * momentum, "The upstream boundary must draw in still ambient air");
}

// The cambered wing behind the engine stands in the slipstream and turns it down behind its trailing edge;
// switched out of the flow, its cells are air again.
void cfdWingSwitchesInAndOutOfTheSlipstream() {
    CFD_simulation airflow(smallTestStandAirflow(30000));
    const auto wing = test_stand::flowObstacle(EngineSceneModel::v8, 2.1f);
    const auto chordPoint = [&](float x, float above_m) { return wing.wingPoint(x, above_m / wing.chord_m, 0.5f); };
    const auto solidAt = [&](const std::array<float, 3>& p) {
        const auto field = airflow.getField();
        int cell[3];
        const int n[3] = {field->nx, field->ny, field->nz};
        for (int axis = 0; axis < 3; ++axis) {
            cell[axis] = std::clamp(int((p[axis] - field->origin_m[axis]) / field->cell_m), 0, n[axis] - 1);
        }
        return field->solid[std::size_t(cell[0] + field->nx * (cell[1] + field->ny * cell[2]))] != 0;
    };
    const auto downwash = [&] {
        const auto field = airflow.getField();
        float mean = 0;
        for (int i = 0; i < 5; ++i) {
            mean += field->sampleVelocity(chordPoint(1.3f, (float(i) - 2) * 0.05f))[2] / 5;
        }
        return mean;
    };
    constexpr float thrust_N = 1500;
    double time_s = 0;
    const auto run = [&](int steps) {
        for (int step = 0; step < steps; ++step) {
            time_s += 0.02;
            airflow.step(uniformDiscLoads(time_s, thrust_N), 0.02f);
        }
    };
    run(200);
    require(airflow.areSwitchableObstaclesEnabled(), "The wing must start in the airflow");
    require(solidAt(chordPoint(0.3f, 0)) && solidAt(chordPoint(0.7f, 0)), "The wing section must be voxelised");
    const float withWing = downwash();
    airflow.setSwitchableObstaclesEnabled(false);
    run(200);
    require(!solidAt(chordPoint(0.3f, 0)) && !solidAt(chordPoint(0.7f, 0)),
            "A wing switched out of the airflow must leave open air");
    const float withoutWing = downwash();
    require(withWing < withoutWing - 0.3f, "The cambered wing must turn the slipstream down behind it");
    airflow.setSwitchableObstaclesEnabled(true);
    run(1);
    require(solidAt(chordPoint(0.3f, 0)), "The wing must return to the airflow when switched back in");
}

// Replacing an obstacle group (moving the flow obstacle from its dialog) turns its old cells back to air and
// voxelises it at its new place.
void cfdObstacleGroupMovesTheFlowObstacle() {
    CFD_simulation airflow(smallTestStandAirflow(30000));
    const auto solidAt = [&](const std::array<float, 3>& p) {
        const auto field = airflow.getField();
        int cell[3];
        const int n[3] = {field->nx, field->ny, field->nz};
        for (int axis = 0; axis < 3; ++axis) {
            cell[axis] = std::clamp(int((p[axis] - field->origin_m[axis]) / field->cell_m), 0, n[axis] - 1);
        }
        return field->solid[std::size_t(cell[0] + field->nx * (cell[1] + field->ny * cell[2]))] != 0;
    };
    const auto before = test_stand::flowObstacle(EngineSceneModel::v8, 2.1f);
    test_stand::FlowObstaclePose pose;
    pose.offset_m = {0, 0, 0.5f};
    const auto after = test_stand::flowObstacle(EngineSceneModel::v8, 2.1f, pose);
    const auto oldSpot = before.wingPoint(0.3f, 0, 0.5f);
    const auto newSpot = after.wingPoint(0.3f, 0, 0.5f);
    airflow.step(uniformDiscLoads(0.02, 0), 0.02f);
    require(solidAt(oldSpot) && !solidAt(newSpot), "The flow obstacle must start at its default place");
    airflow.setObstacleGroup(test_stand::flowObstacleGroup, {after.airflowObstacle()});
    airflow.step(uniformDiscLoads(0.04, 0), 0.02f);
    require(!solidAt(oldSpot) && solidAt(newSpot), "A moved obstacle group must leave air behind and fill its new place");
}

void bladeElementPropellerCouplesWithCFD() {
    CFD_simulation airflow(smallTestStandAirflow(20000));
    // The net air force on the block is a few newtons; the wing's pressure field behind it would mask its sign.
    airflow.setSwitchableObstaclesEnabled(false);
    Propeller<float> propeller(V8AircraftEngineParameters<float>{}.propeller);
    propeller.setHubPosition_m(test_stand::propellerHubX_m);
    propeller.setAirflowCoupling(airflow.getCoupling());
    PropellerAirflowCoupling::DiscLoads loads;
    std::uint64_t version = 0;
    double solved_s = 0;
    for (int step = 0; step < 1500; ++step) {
        propeller.calculateLoads(180.0f);
        propeller.advance(1e-3f);
        if (step % 10 == 9 && airflow.getCoupling()->readLoads(loads, version)) {
            airflow.step(loads, float(loads.time_s - solved_s));
            solved_s = loads.time_s;
        }
    }
    require(propeller.isAirflowCoupled(), "The propeller must take its inflow from the CFD");
    require(propeller.getThrust_N() > 500 && propeller.getMeanInflow_m_s() > 3,
            "The coupled propeller must pull and draw air through the disc");
    require(propeller.getTorque_Nm() < 0, "The air must resist the turning propeller");
    require(propeller.getBlockAirForce_N()[0] < 0, "The CFD slipstream force must reach the engine block");
}

void propellerThrustPullsTheEngineBlockForward() {
    const V8AircraftEngineParameters<double> p;
    EngineBlock<double> block(p.block);
    Driveshaft<double> shaft(8);
    shaft.setPropeller(p.propeller);
    shaft.setEngineBlock(&block);
    constexpr double dt = 1e-3;
    for (int step = 0; step < 4000; ++step) {
        shaft.setSpeed_rad_s(180);
        shaft.calculateForces();
        shaft.updateConfiguration(dt);
        block.updateConfiguration(dt, {});
    }
    const double thrust_N = shaft.getThrust_N();
    const double mountRate_N_m = p.block.mass_kg * std::pow(2 * std::numbers::pi * p.block.mountFrequency_Hz, 2);
    require(thrust_N > 1000, "A turning propeller must pull");
    near(block.getPose().position_m[0], thrust_N / mountRate_N_m, 0.05 * thrust_N / mountRate_N_m,
         "The thrust must deflect the block forward against its mounts");
}

void cfdThreadFollowsTheEngineTime() {
    CFD_simulation airflow(smallTestStandAirflow(8000));
    airflow.start();
    const auto begin = std::chrono::steady_clock::now();
    double time_s = 0;
    while (std::chrono::steady_clock::now() - begin < std::chrono::milliseconds(400)) {
        time_s += 0.005;
        airflow.getCoupling()->publishLoads(uniformDiscLoads(time_s, 800));
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    airflow.stop();
    require(!airflow.isRunning(), "The CFD thread must stop");
    require(airflow.getSimulatedTime_s() > 0.5 * time_s, "The CFD thread must keep up with the loads' time");
    require(airflow.getField() && !airflow.getField()->empty(), "The CFD thread must publish fields");
}

void engineerSkirtAndHairBlowInTheSlipstream() {
    EngineerGirl still({}, 0);
    EngineerGirl blown({}, 0);
    for (int frame = 0; frame < 120; ++frame) {
        still.advance(1.0f / 60, [](const EngineerGirl::Vec3&) { return EngineerGirl::Vec3{}; });
        blown.advance(1.0f / 60, [](const EngineerGirl::Vec3&) { return EngineerGirl::Vec3{-14, 0, 0}; });
    }
    constexpr int hem = EngineerGirl::skirtRows - 1;
    float stillX = 0, stillZ = 0, blownX = 0, blownZ = 0;
    for (int column = 0; column < EngineerGirl::skirtColumns; ++column) {
        const auto s = still.getSkirtNode(hem, column);
        const auto b = blown.getSkirtNode(hem, column);
        require(std::isfinite(b[0]) && std::isfinite(b[2]), "The skirt must stay finite in the wind");
        require(s[2] < EngineerGirl::waistHeight_m - 0.25f, "In still air the skirt must hang down");
        stillX += s[0];
        stillZ += s[2];
        blownX += b[0];
        blownZ += b[2];
    }
    require(blownX < stillX - 0.3f, "The slipstream must blow the skirt downstream");
    require(blownZ > stillZ, "The slipstream must lift the hem");
    require(blown.getTail(0).back()[0] < still.getTail(0).back()[0] - 0.1f,
            "The slipstream must blow the twin tails downstream");
    require(blown.getTotalAirForce_N()[0] < -0.2f, "The air must push the cloth downstream");
    require(std::abs(still.getTotalAirForce_N()[0]) < 0.05f, "Still air must leave the cloth almost unloaded");
}

// The engineer's VRM avatar, when CMake could download it.
const character::Model* engineerAvatar() {
    static const auto model = []() -> std::optional<character::Model> {
        if (!std::filesystem::exists(ENGINE_CHARACTER_MODEL)) {
            std::cout << "Character tests skipped: no avatar at " << ENGINE_CHARACTER_MODEL << '\n';
            return std::nullopt;
        }
        return character::Model::load(ENGINE_CHARACTER_MODEL);
    }();
    return model ? &*model : nullptr;
}

// Loads a synthetic avatar written as a binary glTF from its JSON and float binary chunk.
character::Model loadSyntheticVrm(const std::string& json, const std::vector<float>& data) {
    std::string jsonChunk = json;
    jsonChunk.resize((jsonChunk.size() + 3) & ~std::size_t(3), ' ');
    const auto bytes = data.size() * sizeof(float);
    const auto path = std::filesystem::temp_directory_path() / "combustion_engine_synthetic_test.vrm";
    {
        std::ofstream out(path, std::ios::binary);
        const auto word = [&](uint32_t value) { out.write(reinterpret_cast<const char*>(&value), 4); };
        word(0x46546C67u);
        word(2);
        word(uint32_t(12 + 8 + jsonChunk.size() + 8 + bytes));
        word(uint32_t(jsonChunk.size()));
        word(0x4E4F534Au);
        out.write(jsonChunk.data(), std::streamsize(jsonChunk.size()));
        word(uint32_t(bytes));
        word(0x004E4942u);
        out.write(reinterpret_cast<const char*>(data.data()), std::streamsize(bytes));
    }
    auto model = character::Model::load(path);
    std::filesystem::remove(path);
    return model;
}

// A user's VRM 0.x avatar faces -Z in Unity's convention; it must arrive turned to the VRM 1.0 frame with its
// humanoid, expressions and spring bones translated.
void vrm0AvatarLoadsIntoTheVrm1Frame() {
    const std::string json = R"({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],
        "nodes":[{"name":"Hips","translation":[0,0.9,0.1],"children":[1,2]},
                 {"name":"Hair","translation":[0.05,0.1,0]},{"name":"Body","mesh":0}],
        "meshes":[{"primitives":[{"attributes":{"POSITION":0},"targets":[{"POSITION":1}]}]}],
        "accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"},
                     {"bufferView":1,"componentType":5126,"count":3,"type":"VEC3"}],
        "bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":36},{"buffer":0,"byteOffset":36,"byteLength":36}],
        "buffers":[{"byteLength":72}],
        "extensions":{"VRM":{"meta":{"title":"Test"},"humanoid":{"humanBones":[{"bone":"hips","node":0}]},
            "blendShapeMaster":{"blendShapeGroups":[{"name":"Joy","presetName":"joy",
                "binds":[{"mesh":0,"index":0,"weight":50}]}]},
            "secondaryAnimation":{"colliderGroups":[],"boneGroups":[{"comment":"Hair","stiffiness":0.8,
                "gravityPower":0.2,"gravityDir":{"x":1,"y":0,"z":0},"dragForce":0.4,"hitRadius":0.02,
                "bones":[1],"colliderGroups":[]}]}}}})";
    const std::vector<float> data{0.1f, 1.0f, 0.2f, 0.2f, 1.0f, 0.2f, 0.1f, 1.1f, 0.2f,
                                  0.01f, 0, 0.02f, 0.01f, 0, 0.02f, 0.01f, 0, 0.02f};
    const auto model = loadSyntheticVrm(json, data);
    const auto near = [](character::Vec3 a, character::Vec3 b) { return character::length(a - b) < 1e-5f; };
    require(model.vrmVersion == 0 && model.title == "Test" && model.bone("hips") == 0, "VRM 0.x meta and humanoid");
    require(near(model.vertices[0].position, {-0.1f, 1.0f, -0.2f}) && near(model.nodes[0].rest.translation, {0, 0.9f, -0.1f}),
            "A VRM 0.x avatar must be turned around to face +Z");
    const auto happy = model.expressions.find("happy");
    require(happy != model.expressions.end() && happy->second.morphs.size() == 1
                && std::abs(happy->second.morphs[0].second - 0.5f) < 1e-6f
                && near(model.morphs[happy->second.morphs[0].first].positionDeltas[0], {-0.01f, 0, -0.02f}),
            "The joy preset must become a half-weight 'happy' with turned morph deltas");
    require(model.springs.size() == 1 && model.springs[0].joints.size() == 2 && model.springs[0].joints[0].node == 1
                && model.nodes[model.springs[0].joints[1].node].parent == 1
                && near(model.springs[0].joints[0].gravityDirection, {-1, 0, 0}),
            "A VRM 0.x bone group must become a spring chain ending in a tail");
    character::Rig rig(model);
    std::vector<character::Rig::SkinnedVertex> skinned;
    rig.skin(skinned);
    require(near(skinned[0].position, {-0.1f, 1.9f, -0.3f}), "The turned mesh must ride on its turned node");
}

void characterRestPoseSkinsToTheBindPose() {
    const auto* model = engineerAvatar();
    if (!model) {
        return;
    }
    require(model->vertices.size() > 10'000 && model->primitives.size() > 5, "The avatar must have its meshes");
    for (const char* bone : {"hips", "head", "leftHand", "rightFoot", "leftLowerArm"}) {
        require(model->bone(bone) >= 0, "The avatar must map its humanoid bones");
    }
    require(model->expressions.contains("blink") && !model->springs.empty() && !model->constraints.empty(),
            "The avatar must bring expressions, spring bones and node constraints");
    character::Rig rig(*model);
    std::vector<character::Rig::SkinnedVertex> skinned;
    rig.skin(skinned);
    // Only clothes the avatar tucks under her skin (a collar rim) are lifted onto it; all else is the bind pose.
    std::vector<bool> clothing(skinned.size(), false);
    for (const auto& primitive : model->primitives) {
        if (primitive.material >= 0 && model->materials[primitive.material].name.find("_CLOTH") != std::string::npos) {
            for (uint32_t k = primitive.firstIndex; k < primitive.firstIndex + primitive.indexCount; ++k) {
                clothing[model->indices[k]] = true;
            }
        }
    }
    float worst = 0, lifted = 0;
    for (std::size_t i = 0; i < skinned.size(); ++i) {
        const float moved = character::length(skinned[i].position - model->vertices[i].position);
        (clothing[i] ? lifted : worst) = std::max(clothing[i] ? lifted : worst, moved);
    }
    require(lifted < 0.012f, "At rest the collider may only lift tucked-in cloth onto the skin");
    require(worst < 3e-3f, "Skinning the rest pose must reproduce the bind pose");

    // Lowering the arms must carry the twist helpers with them: no vertex is left out at T-pose reach.
    rig.setRotation("leftUpperArm", character::rotateZ(-1.2f));
    rig.setRotation("rightUpperArm", character::rotateZ(1.2f));
    rig.solve();
    rig.skin(skinned);
    float reach = 0;
    for (const auto& v : skinned) {
        if (v.position.y > 1.1f) {
            reach = std::max(reach, std::abs(v.position.x));
        }
    }
    require(reach < 0.3f, "Lowered arms must leave nothing stretched out at shoulder height");
}

// The avatar's own clothes are found from its tags and loaded by the wind panel by panel, within their swing limit.
void characterOwnClothIsBlownGentlyByTheWind() {
    const auto* model = engineerAvatar();
    if (!model) {
        return;
    }
    character::Rig still(*model), windy(*model);
    bool hair = false, cloth = false;
    for (std::size_t k = 0; k < model->springs.size(); ++k) {
        hair |= model->springs[k].name == "Hair" && still.springKind(k) == character::Rig::SpringKind::hair;
        cloth |= model->springs[k].name == "TopsUpperLeg" && still.springKind(k) == character::Rig::SpringKind::cloth;
    }
    require(hair && cloth, "The spring tags must tell her hair from her shirt hem");
    float area = 0;
    for (const auto& panel : still.clothPanels()) {
        require(panel.area_m2 > 0 && panel.flatness >= 0 && panel.flatness <= 1,
                "Every cloth panel must have an area and a flatness");
        area += panel.area_m2;
    }
    require(area > 0.02f && area < 1.0f, "The shirt hem and sleeves must cover a plausible area");

    const auto calm = [](const character::Vec3&) { return character::Vec3{}; };
    const auto gale = [](const character::Vec3&) { return character::Vec3{0, 0, -14}; };  // from her front
    for (int frame = 0; frame < 180; ++frame) {
        still.simulateSprings(1.0f / 60, calm);
        windy.simulateSprings(1.0f / 60, gale);
    }
    float stillZ = 0, windyZ = 0, widest = 0;
    for (const auto& spring : model->springs) {
        if (spring.name != "TopsUpperLeg") {
            continue;
        }
        const int head = spring.joints.front().node, tail = spring.joints.back().node;
        const auto a = still.world(tail).translation - still.world(head).translation;
        const auto b = windy.world(tail).translation - windy.world(head).translation;
        stillZ += still.world(tail).translation.z;
        windyZ += windy.world(tail).translation.z;
        const float c = character::dot(a, b) / (character::length(a) * character::length(b));
        widest = std::max(widest, std::acos(std::clamp(c, -1.0f, 1.0f)));
    }
    require(windyZ < stillZ - 0.01f, "The wind must blow the shirt hem downstream");
    require(widest < character::Rig::maxClothSwing_rad + 0.1f, "The hem must ruffle, not lift beyond its swing limit");
    character::Vec3 load;
    for (const auto& force : windy.airForces()) {
        load += force.force_N;
    }
    require(load.z < -0.05f, "The air must push her clothes and hair downstream");
}

// The air on a body's surface is read from the fluid around it, never from the obstacle's dead cells.
void airflowSampleOnABodyReadsTheAirAroundIt() {
    AirflowField field;
    field.nx = field.ny = field.nz = 7;
    field.cell_m = 0.1f;
    field.velocity_m_s.assign(343, {3, 0, 0});
    field.pressure_Pa.assign(343, 0);
    field.solid.assign(343, 0);
    for (int k = 2; k <= 4; ++k) {
        for (int j = 2; j <= 4; ++j) {
            for (int i = 2; i <= 4; ++i) {
                field.solid[std::size_t(i + 7 * (j + 7 * k))] = 1;
                field.velocity_m_s[std::size_t(i + 7 * (j + 7 * k))] = {0, 0, 0};
            }
        }
    }
    for (const AirflowField::Vec3 p : {AirflowField::Vec3{0.35f, 0.35f, 0.35f}, AirflowField::Vec3{0.3f, 0.4f, 0.33f}}) {
        require(std::abs(field.sampleVelocity(p)[0]) < 0.5f, "Plain sampling inside the body reads its dead cells");
        const auto air = field.sampleAirVelocity(p);
        require(std::abs(air[0] - 3) < 1e-4f && std::abs(air[1]) < 1e-6f && std::abs(air[2]) < 1e-6f,
                "Inside the body, the air sample must read the flow just outside it");
    }
    const auto edge = field.sampleAirVelocity({0.2f, 0.35f, 0.35f});
    require(std::abs(edge[0] - 3) < 1e-4f, "On the body's edge, only the fluid cells count");

    // A point on either leg is read just beside that leg's side of her body, not in her lee.
    const EngineerGirl girl({}, 0);
    for (const float side : {-1.0f, 1.0f}) {
        const auto out = girl.outsideAirflowObstacles({0.01f, side * 0.06f, 0.5f}, 0.1f);
        require(side * out[1] >= 0.2f && std::abs(out[2] - 0.5f) < 1e-5f,
                "A leg's wind sample must sit outside her body on that leg's side");
    }
}

// An avatar's own skirt, tagged the way VRoid exports it (a "Skirt" spring on J_Sec_*_Skirt bones), is told
// from her tags and swings as BET cloth panels: gently downstream, within the swing limit.
void avatarOwnSkirtIsBlownGentlyByTheWind() {
    const std::string json = R"({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],
        "nodes":[{"name":"J_Bip_C_Hips","translation":[0,0.9,0],"children":[1,3]},
                 {"name":"J_Sec_L_Skirt_01","translation":[0.1,-0.05,0],"children":[2]},
                 {"name":"J_Sec_L_Skirt_02","translation":[0,-0.15,0]},{"name":"Body","mesh":0}],
        "meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],
        "accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"}],
        "bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":36}],"buffers":[{"byteLength":36}],
        "extensions":{"VRM":{"meta":{"title":"Skirted"},"humanoid":{"humanBones":[{"bone":"hips","node":0}]},
            "secondaryAnimation":{"colliderGroups":[],"boneGroups":[{"comment":"Skirt","stiffiness":1,
                "gravityPower":0,"gravityDir":{"x":0,"y":-1,"z":0},"dragForce":0.4,"hitRadius":0.02,
                "bones":[1],"colliderGroups":[]}]}}}})";
    const auto model = loadSyntheticVrm(json, {0, 1.6f, 0, 0.05f, 1.6f, 0, 0, 1.65f, 0});
    character::Rig still(model), windy(model);
    require(model.springs.size() == 1 && still.springKind(0) == character::Rig::SpringKind::cloth
                && !still.clothPanels().empty(),
            "The avatar's own skirt must be told from her tags and loaded as cloth panels");
    const auto calm = [](const character::Vec3&) { return character::Vec3{}; };
    const auto gale = [](const character::Vec3&) { return character::Vec3{0, 0, -14}; };  // from her front
    for (int frame = 0; frame < 180; ++frame) {
        still.simulateSprings(1.0f / 60, calm);
        windy.simulateSprings(1.0f / 60, gale);
    }
    const auto& joints = model.springs[0].joints;
    const int head = joints.front().node, tail = joints[1].node;
    const auto a = still.world(tail).translation - still.world(head).translation;
    const auto b = windy.world(tail).translation - windy.world(head).translation;
    const float swing = std::acos(std::clamp(character::dot(a, b) / (character::length(a) * character::length(b)), -1.0f, 1.0f));
    require(windy.world(tail).translation.z < still.world(tail).translation.z - 0.01f,
            "The wind must blow her skirt downstream");
    require(swing < character::Rig::maxClothSwing_rad + 0.05f, "Her skirt must ruffle gently, not lift");
}

// Her shorts carry no spring bones but still ruffle in the wind, a little, and no pose sinks clothes into her body.
void characterGarmentsRuffleWithoutClipping() {
    const auto* model = engineerAvatar();
    if (!model) {
        return;
    }
    character::Rig still(*model), windy(*model);
    require(windy.looseGarmentPointCount() > 100, "Her shorts and shirt must be loose garment fabric");
    const auto gale = [](const character::Vec3&) { return character::Vec3{0, 0, -14}; };
    for (int frame = 0; frame < 60; ++frame) {
        windy.simulateGarments(1.0f / 60, gale);
    }
    std::vector<character::Rig::SkinnedVertex> rest, blown;
    still.skin(rest);
    windy.skin(blown);
    const auto moved = [&](const char* material) {
        float most = 0;
        for (const auto& primitive : model->primitives) {
            if (primitive.material < 0 || model->materials[primitive.material].name.find(material) == std::string::npos) {
                continue;
            }
            for (uint32_t k = primitive.firstIndex; k < primitive.firstIndex + primitive.indexCount; ++k) {
                const uint32_t v = model->indices[k];
                most = std::max(most, character::length(blown[v].position - rest[v].position));
            }
        }
        return most;
    };
    const float shorts = moved("Bottoms");
    require(shorts > 0.002f && shorts < 0.03f, "The wind must ruffle her shorts gently");
    require(moved("Shoes") < 1e-5f, "Her shoes must not flutter");
    require(windy.clothPenetration_m(blown) < 1e-4f, "Blown clothes must stay out of her body");
    require(still.clothPenetration_m(rest) < 1e-4f, "Her clothes must lie outside her skin at rest");

    // A leg crossed over the other and arms pressed to her sides would sink the skinned fabric into her.
    character::Rig posed(*model);
    posed.setRotation("leftUpperLeg", character::axisAngle({0, 0, 1}, -0.45f));
    posed.setRotation("rightUpperArm", character::axisAngle({0, 0, 1}, 1.5f));
    posed.setRotation("leftUpperArm", character::axisAngle({0, 0, 1}, -1.5f));
    posed.solve();
    std::vector<character::Rig::SkinnedVertex> skinned;
    posed.skin(skinned);
    require(posed.clothPenetration_m(skinned) < 1e-4f, "No pose may sink her clothes into her body");
}

void characterIdlesOnTheGroundAndBracesInTheWind() {
    const auto* model = engineerAvatar();
    if (!model) {
        return;
    }
    character::Rig calmRig(*model), windyRig(*model), breezyRig(*model);
    character::EngineerAnimator calm(calmRig), windy(windyRig), breezy(breezyRig);
    const auto still = [](const character::Vec3&) { return character::Vec3{}; };
    const auto gale = [](const character::Vec3&) { return character::Vec3{0, 0, -24}; };  // from her front
    const auto breeze = [](const character::Vec3&) { return character::Vec3{0, 0, -11}; };
    const float restFoot = calmRig.restWorld(model->bone("leftFoot")).translation.y;
    std::vector<character::Rig::SkinnedVertex> skinned;
    for (int frame = 0; frame < 240; ++frame) {
        calm.update(1.0f / 60, still);
        windy.update(1.0f / 60, gale);
        breezy.update(1.0f / 60, breeze);
        const float lowestFoot = std::min(calmRig.position("leftFoot").y, calmRig.position("rightFoot").y);
        require(std::abs(lowestFoot - restFoot) < 0.01f, "The idle animation must keep a foot on the ground");
        require(calmRig.position("leftHand").y < 1.05f && calmRig.position("rightHand").y < 1.05f,
                "Idle, her arms must hang down from the T-pose");
    }
    calmRig.skin(skinned);
    float lowestVertex = 1e9f;
    for (const auto& v : skinned) {
        lowestVertex = std::min(lowestVertex, v.position.y);
    }
    require(lowestVertex > -0.03f, "The idle pose must not sink through the deck");
    require(calm.brace() < 0.02f && windy.brace() > 0.9f, "The gale, and only the gale, must make her brace");
    require(breezy.brace() > 0.5f && breezy.reach() < 0.02f && windy.reach() > 0.9f,
            "She must lean into a stiff breeze but raise her hands only in the gale");
    require(windyRig.position("rightHand").y > windyRig.position("upperChest").y,
            "Braced, her right hand must hold her hair");
    if (model->bone("leftMiddleProximal") >= 0) {
        require(windyRig.position("leftMiddleProximal").y < windyRig.position("leftHand").y - 0.02f,
                "Holding her skirt down, her left fingers must point down along her thigh");
    }
    require(windyRig.position("head").z > calmRig.position("head").z + 0.02f, "Braced, she must lean into the wind");

    // The long hair streams downstream and loads the air.
    float calmTips = 0, windyTips = 0;
    int tips = 0;
    for (const auto& spring : model->springs) {
        if (spring.name == "Hair" && spring.joints.size() >= 6) {
            calmTips += calmRig.world(spring.joints.back().node).translation.z;
            windyTips += windyRig.world(spring.joints.back().node).translation.z;
            ++tips;
        }
    }
    require(tips > 0 && windyTips / float(tips) < calmTips / float(tips) - 0.04f, "The gale must blow her hair back");
    character::Vec3 load{};
    for (const auto& force : windyRig.airForces()) {
        load += force.force_N;
    }
    require(load.z < -0.05f, "The hair must drag on the air flowing past it");
}

void starterCranksOnlyAtCrankingSpeed() {
    // Magnetos off: the starter alone must settle at a slow cranking speed instead of spinning the engine up.
    auto engine = createV8AircraftEngine<double>({.throttle = 0.1});
    for (std::size_t magneto = 0; magneto < engine.getMagnetoCount(); ++magneto) {
        engine.setMagnetoEnabled(magneto, false);
    }
    const double noLoad_rpm = engine.getStarterParameters().noLoadSpeed_rpm;
    engine.setStarterEngaged(true);
    double peak_rpm = 0;
    for (double t = 0; t < 3; t += 1e-5) {
        engine.evolveState(1e-5);
        if (t > 1) {
            peak_rpm = std::max(peak_rpm, engine.getCranckshaftRPM());
        }
    }
    require(peak_rpm > 150 && peak_rpm < noLoad_rpm, "The starter must crank at a slow, magneto-sparking speed");

    // A running engine overruns the starter clutch: no torque, no braking.
    engine.setStarterEngaged(false);
    engine.getCrankshaft()->setSpeed_rad_s(2 * noLoad_rpm * std::numbers::pi / 30);
    engine.setStarterEngaged(true);
    near(engine.getStarterTorque_Nm(), 0, 0, "The overrunning clutch must free the starter above its speed");
    engine.getCrankshaft()->setSpeed_rad_s(0);
    near(engine.getStarterTorque_Nm(), engine.getStarterParameters().stallTorque_Nm, 1e-9,
         "At standstill the starter delivers its stall torque");
    engine.setStarterEngaged(false);
    near(engine.getStarterTorque_Nm(), 0, 0, "A released starter delivers no torque");
}

void inertiaStarterWindsUpAndCranks() {
    // Magnetos off; a strong winding motor so the flywheel is wound up within a short test.
    auto engine = createV8AircraftEngine<double>({.throttle = 0.1});
    for (std::size_t magneto = 0; magneto < engine.getMagnetoCount(); ++magneto) {
        engine.setMagnetoEnabled(magneto, false);
    }
    auto parameters = engine.getInertiaStarterParameters();
    parameters.motorStallTorque_Nm = 60;
    engine.configureInertiaStarter(parameters);
    const auto run = [&](double duration_s, auto&& probe) {
        for (double t = 0; t < duration_s; t += 1e-5) {
            engine.evolveState(1e-5);
            probe();
        }
    };
    engine.setInertiaStarterSwitch(InertiaStarterSwitch::wind);
    run(0.5, [] {});
    const auto wound = engine.getInertiaStarterStatus().value();
    require(wound.phase == InertiaStarterPhase::winding && wound.flywheelSpeed_rpm > 8000,
            "Holding the switch down must wind the flywheel up");
    require(std::abs(engine.getCranckshaftRPM()) < 5, "Winding must not turn the crankshaft");

    // Released, the switch springs to neutral: the flywheel coasts and the crankshaft stays still.
    engine.setInertiaStarterSwitch(InertiaStarterSwitch::neutral);
    run(0.05, [] {});
    const auto coasting = engine.getInertiaStarterStatus().value();
    require(coasting.phase == InertiaStarterPhase::idle && coasting.flywheelSpeed_rpm > 0.95 * wound.flywheelSpeed_rpm
                && coasting.flywheelSpeed_rpm < wound.flywheelSpeed_rpm && coasting.clutchTorque_Nm == 0,
            "In neutral the flywheel must coast freely, disengaged");
    require(std::abs(engine.getCranckshaftRPM()) < 5, "A coasting flywheel must not turn the crankshaft");

    engine.setInertiaStarterSwitch(InertiaStarterSwitch::engage);
    const double capacity_Nm = parameters.clutchSlipTorque_Nm * parameters.clutchBreakawayFactor;
    double peakTorque_Nm = 0, peak_rpm = 0;
    bool slipped = false;
    run(1.0, [&] {
        const auto status = engine.getInertiaStarterStatus().value();
        peakTorque_Nm = std::max(peakTorque_Nm, status.clutchTorque_Nm);
        slipped = slipped || status.slipPower_W > 0;
        peak_rpm = std::max(peak_rpm, engine.getCranckshaftRPM());
    });
    const auto cranking = engine.getInertiaStarterStatus().value();
    require(cranking.phase == InertiaStarterPhase::meshed, "Holding the switch up must keep the jaw meshed");
    require(slipped && peakTorque_Nm <= capacity_Nm * (1 + 1e-9), "The slip clutch must limit the cranking torque");
    require(cranking.flywheelEnergy_J < wound.flywheelEnergy_J, "Cranking must draw on the flywheel's energy");
    require(peak_rpm > 50 && peak_rpm < wound.flywheelSpeed_rpm / parameters.reductionRatio * 1.3,
            "The jaw must crank the engine at about the flywheel speed over the reduction ratio");

    // A firing engine overruns the ramped jaw, which never brakes it; neutral then throws the jaw out.
    engine.getCrankshaft()->setSpeed_rad_s(1000 * std::numbers::pi / 30);
    run(0.01, [&] {
        require(engine.getInertiaStarterStatus()->clutchTorque_Nm == 0, "An overrunning engine must not be braked");
    });
    engine.setInertiaStarterSwitch(InertiaStarterSwitch::neutral);
    engine.evolveState(1e-5);
    require(engine.getInertiaStarterStatus()->phase == InertiaStarterPhase::idle,
            "Releasing the switch must throw the starter jaw out");
}

void oilAndCoolantCarryTheFrictionHeat() {
    // A float wall creeping towards its coolant changes by less than a float ulp per step; it must still move.
    FuelComposition<float> air;
    air.oxygenFraction = 0.22f;
    air.inertGasFraction = 0.78f;
    air.mass_kg = 0.001f;
    PipeComponent<float> jacketed(air, 300, 0.001f);
    jacketed.setWallThermalProperties(100, 1, 400);
    for (int step = 0; step < 100'000; ++step) {
        jacketed.evolve(1e-5f, 0);
    }
    near(jacketed.getWallTemperature_Kelvin(), 400 - 100 * std::exp(-0.01), 1e-3,
         "A float wall must relax towards its coolant even when each step is below float resolution");
    near(jacketed.takeExternalHeat_J(), -100 * (jacketed.getWallTemperature_Kelvin() - 300), 0.05,
         "The heat the wall takes from its coolant must be accounted for");
    near(jacketed.takeExternalHeat_J(), 0, 0, "Taking the external heat must reset it");

    // The V8 motored at a fixed speed, magnetos off, after soaking at a uniform temperature.
    const auto motor = [](double soak_K) {
        auto engine = createV8AircraftEngine<double>({.throttle = 0.1});
        engine.soakAtTemperature_K(soak_K);
        for (std::size_t magneto = 0; magneto < engine.getMagnetoCount(); ++magneto) {
            engine.setMagnetoEnabled(magneto, false);
        }
        for (int step = 0; step < 30'000; ++step) {
            engine.getCrankshaft()->setSpeed_rad_s(150);
            engine.evolveState(1e-5);
        }
        return std::pair{*engine.getLubricationState(), *engine.getCoolantState()};
    };
    const auto [coldOil, coldCoolant] = motor(Constants::roomTemperature_Kelvin);
    const auto [warmOil, warmCoolant] = motor(360);
    require(coldOil.oilViscosity_Pas > 10 * warmOil.oilViscosity_Pas, "Warm oil must be much thinner than cold oil");
    require(coldOil.frictionPower_W > 1.5 * warmOil.frictionPower_W && warmOil.frictionPower_W > 0,
            "Thick cold oil must cost more friction than warm oil");
    require(warmOil.mainBearingTemperature_K > warmOil.oilTemperature_K + 0.01
                && warmOil.hottestRodBearingTemperature_K > warmOil.oilTemperature_K + 0.01,
            "Friction must heat the bearings above the oil that cools them");
    require(warmOil.oilTemperature_K > 360, "The heat the bearings shed must warm the oil");

    const auto [hotOil, hotCoolant] = motor(380);
    require(coldCoolant.thermostatOpening < 0.01 && hotCoolant.thermostatOpening > 0.99,
            "The thermostat must stay shut while cold and open fully above its range");
    require(hotCoolant.radiatorHeat_W > 10 * std::max(coldCoolant.radiatorHeat_W, 1.0),
            "An open thermostat must send the coolant through the radiator");
}}

int main() {
    const std::array tests = {
        phaseChangeConservesEnergy, heatExchangeAndMixing, combustionConservesMassAndEnergy,
        vaporAndGasBothBurn, ignitionDependsOnOctanePressureAndTemperature,
        noUncommandedCombustion, timestepConsistencyAndFloat, invalidInputsAndNoOps,
        idealGasPressure, adiabaticVolumeChange,
        pressureDrivenExchangeConservesState, connectionFlowLawAndDirection, smallFloatOutflowFromLargeReservoir,
        exchangeIsIndependentOfThermodynamics, invalidParcelInputs,
        pressureIntegrationAndFloat, explicitVolumeChangesAndStoredPressure,
        engineConnectionsSurviveMovesAndExchange, networkExchangePrecedesThermodynamics,
        twoStrokeEngineRunsOnItsOwnCombustion, camValveFollowsFourStrokeCycle, fuelInjectorAlwaysHoldsFreshMixture,
        sparkplugWindowWrapsAroundFullTurn, magnetoSuppliesOneSparkPerPulse,
        pistonMassLoadsTheCrankshaftAndBlock, engineBlockMountSettlesAndFactoryV8Moves,
        engineSceneTracksIndependentExhaustBanks,
        transmissionLocksDriveshaftToCrankshaft, audioSynthesisResamplesExhaustPulses,
        audioLimiterLowersGainAheadOfPeaks, audioCompressorRidesTheLoudnessSlowly, audioAtmosphereLeavesDecayingTail,
        atmosphericPropagationModelsOutdoorPaths, propellerSoundFollowsBladesAndSlipstream,
        pipeWallExchangesHeatWithGasAndSurroundings, v12AircraftEngineFiresInMerlinOrder,
        v8AircraftEngineFiresInOrder, engineWorkThreadRunsInRealTimeAndStopsSafely,
        throttleAndMixtureControlTheV8Intake, injectedLiquidFuelJoinsTheCharge, starterCranksOnlyAtCrankingSpeed, inertiaStarterWindsUpAndCranks,
        oilAndCoolantCarryTheFrictionHeat,
        cfdActuatorDiscDrivesMomentumTheorySlipstream, cfdOpenBoundariesDrawInStillAir, cfdWingSwitchesInAndOutOfTheSlipstream, cfdObstacleGroupMovesTheFlowObstacle, bladeElementPropellerCouplesWithCFD, propellerThrustPullsTheEngineBlockForward, cfdThreadFollowsTheEngineTime,
        engineerSkirtAndHairBlowInTheSlipstream, characterRestPoseSkinsToTheBindPose,
        avatarOwnSkirtIsBlownGentlyByTheWind, airflowSampleOnABodyReadsTheAirAroundIt,
        characterIdlesOnTheGroundAndBracesInTheWind, characterOwnClothIsBlownGentlyByTheWind, characterGarmentsRuffleWithoutClipping,
        vrm0AvatarLoadsIntoTheVrm1Frame};
    for (std::size_t testIndex = 0; testIndex < tests.size(); ++testIndex) {
        try {
            tests[testIndex]();
        } catch (const std::exception& error) {
            std::cerr << "Test group " << testIndex << ": " << error.what() << '\n';
            return 1;
        }
    }
    std::cout << tests.size() << " thermodynamics test groups passed\n";
}
