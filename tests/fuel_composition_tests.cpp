#include "fuel_composition.hpp"
#include "gas_connection.hpp"
#include "combustion_engine.hpp"
#include "constants.hpp"
#include <iostream>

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
    return fuel;
}

double isoOctaneEnthalpy(const FuelComposition<double>& fuel) {
    return fuel.liquidFuelFraction * 2120 * (fuel.liquidFuelTemperature_Kelvin - Constants::roomTemperature_Kelvin)
           + fuel.vaporisedFuelFraction * (1700 * (fuel.vaporisedFuelTemperature_Kelvin - Constants::roomTemperature_Kelvin) + 307000)
           + fuel.gasFuelFraction * (1700 * (fuel.gasFuelTemperature_Kelvin - Constants::roomTemperature_Kelvin) + 307000)
           + fuel.exhaustGasFraction * 1300 * (fuel.exhaustGasTemperature_Kelvin - Constants::roomTemperature_Kelvin)
           + (fuel.oxygenFraction * 918 + fuel.inertGasFraction * 1040)
             * (fuel.oxidizerTemperature_Kelvin - Constants::roomTemperature_Kelvin);
}

void phaseChangeConservesEnergy() {
    FuelComposition<double> liquid;
    liquid.octaneRating = 100;
    liquid.liquidFuelFraction = 0.1;
    liquid.inertGasFraction = 0.9;
    liquid.liquidFuelTemperature_Kelvin = liquid.oxidizerTemperature_Kelvin = 350;
    const double initialEnergy = isoOctaneEnthalpy(liquid);
    auto pressurized = liquid;
    liquid.evolveThermodynamics(0.0001, 350, 101.325);
    pressurized.evolveThermodynamics(0.0001, 350, 1000);
    require(liquid.vaporisedFuelFraction > 0, "Warm liquid must evaporate into dry gas");
    require(liquid.liquidFuelTemperature_Kelvin < 350, "Evaporation must absorb sensible heat");
    require(pressurized.vaporisedFuelFraction < liquid.vaporisedFuelFraction,
            "Higher pressure must suppress evaporation");
    near(totalMass(liquid), 1, 1e-14, "Phase change must conserve mass");
    near(isoOctaneEnthalpy(liquid), initialEnergy, 1e-8, "Evaporation must conserve enthalpy");

    FuelComposition<double> vapor;
    vapor.octaneRating = 100;
    vapor.vaporisedFuelFraction = 1;
    vapor.vaporisedFuelTemperature_Kelvin = 300;
    const double vaporEnergy = isoOctaneEnthalpy(vapor);
    vapor.evolveThermodynamics(0.0001, 300, 101.325);
    require(vapor.liquidFuelFraction > 0, "Supersaturated pure vapor must condense");
    require(vapor.vaporisedFuelTemperature_Kelvin > 300, "Condensation must release latent heat");
    near(isoOctaneEnthalpy(vapor), vaporEnergy, 1e-8, "Condensation must conserve enthalpy");

    FuelComposition<double> boiling;
    boiling.octaneRating = 100;
    boiling.liquidFuelFraction = 1;
    boiling.liquidFuelTemperature_Kelvin = 400;
    const double boilingEnergy = isoOctaneEnthalpy(boiling);
    boiling.evolveThermodynamics(0.0001, 400, 101.325);
    require(boiling.vaporisedFuelFraction > 0, "Pure superheated liquid must boil");
    near(isoOctaneEnthalpy(boiling), boilingEnergy, 1e-8, "Boiling must conserve enthalpy");
}

void heatExchangeAndMixing() {
    FuelComposition<double> inert;
    inert.octaneRating = 100;
    inert.inertGasFraction = 1;
    inert.oxidizerTemperature_Kelvin = 500;
    inert.evolveThermodynamics(0.02, 300, 101.325);
    near(inert.oxidizerTemperature_Kelvin, 300 + 200 * std::exp(-0.02 / 0.1),
         1e-10, "Sensible heat exchange must follow Newton cooling");

    FuelComposition<double> mixed;
    mixed.octaneRating = 100;
    mixed.gasFuelFraction = mixed.inertGasFraction = 0.5;
    mixed.gasFuelTemperature_Kelvin = 400;
    mixed.oxidizerTemperature_Kelvin = 300;
    const double energy = isoOctaneEnthalpy(mixed);
    const double equilibrium = Constants::roomTemperature_Kelvin + (energy - 0.5 * 307000) / (0.5 * (1700 + 1040));
    mixed.evolveThermodynamics(0.0001, equilibrium, 101.325);
    near(isoOctaneEnthalpy(mixed), energy, 1e-8, "Internal thermal mixing must conserve energy");
    near(mixed.gasFuelTemperature_Kelvin, mixed.oxidizerTemperature_Kelvin, 0,
         "Phases must share a thermal equilibrium temperature");
}

void combustionConservesMassAndEnergy() {
    auto fuel = gasMixture<100>(400);
    const double initialEnergy = isoOctaneEnthalpy(fuel);
    fuel.evolveThermodynamics(0.0001, 400, 101.325, true);
    const double burned = 0.05 - fuel.gasFuelFraction;
    const double oxygenPerFuel = 12.5 * 31.998 / 114.2285;
    require(burned > 0 && fuel.flameIgnited, "Spark must initiate combustion");
    near(0.22 - fuel.oxygenFraction, burned * oxygenPerFuel, 1e-14,
         "Combustion must consume stoichiometric oxygen");
    near(fuel.exhaustGasFraction, burned * (1 + oxygenPerFuel), 1e-14,
         "Exhaust must contain both reacted fuel and oxygen mass");
    near(totalMass(fuel), 1, 1e-14, "Combustion must conserve total mass");
    near(isoOctaneEnthalpy(fuel), initialEnergy + burned * 44300000, 1e-8,
         "Combustion must account for chemical and sensible energy");
    const double before = fuel.gasFuelFraction;
    fuel.evolveThermodynamics(0.0001, 400, 101.325);
    require(fuel.gasFuelFraction < before, "Established combustion must persist without another spark");

    auto starved = gasMixture<100>(400);
    starved.gasFuelFraction = 0.1;
    starved.oxygenFraction = 0.001;
    starved.inertGasFraction = 0.899;
    starved.evolveThermodynamics(0.0001, 400, 101.325, true);
    near(starved.oxygenFraction, 0, 1e-18, "Combustion must stop at the oxygen limit");
    near(starved.gasFuelFraction, 0.1 - 0.001 / oxygenPerFuel, 1e-14,
         "Oxygen-starved fuel must remain unburned");
    require(!starved.flameIgnited, "The flame must extinguish when oxygen is exhausted");
    near(totalMass(starved), 1, 1e-14, "Oxygen-limited combustion must conserve mass");
}

void vaporAndGasBothBurn() {
    auto fuel = gasMixture<100>(700);
    fuel.gasFuelFraction = fuel.vaporisedFuelFraction = 0.025;
    fuel.vaporisedFuelTemperature_Kelvin = 700;
    fuel.evolveThermodynamics(0.0001, 700, 101.325, true);
    require(fuel.gasFuelFraction < 0.025 && fuel.vaporisedFuelFraction < 0.025,
            "Both combustible gas fields must participate in combustion");
    near(totalMass(fuel), 1, 1e-14, "Mixed vapor/gas combustion must conserve mass");
}

void ignitionDependsOnOctanePressureAndTemperature() {
    auto lowOctane = gasMixture<70>(900);
    auto highOctane = gasMixture<100>(900);
    lowOctane.evolveThermodynamics(0.0015, 900, 3000);
    highOctane.evolveThermodynamics(0.0015, 900, 3000);
    require(lowOctane.flameIgnited && lowOctane.exhaustGasFraction > 0,
            "Low-octane fuel must autoignite sooner");
    require(!highOctane.flameIgnited && highOctane.exhaustGasFraction == 0,
            "High-octane fuel must resist autoignition at the same conditions");
    auto base = gasMixture<100>(900);
    auto hot = gasMixture<100>(1100);
    auto compressed = base;
    base.evolveThermodynamics(0.0001, 900, 3000);
    hot.evolveThermodynamics(0.0001, 1100, 3000);
    compressed.evolveThermodynamics(0.0001, 900, 6000);
    const double delay = 0.01768 * std::pow(3000 / 101.325, -1.7) * std::exp(3800.0 / 900);
    near(base.autoignitionIntegral, 0.0001 / delay, 1e-14,
         "Induction must use seconds, atmospheres and the stated delay correlation");
    require(hot.autoignitionIntegral > base.autoignitionIntegral
            && compressed.autoignitionIntegral > base.autoignitionIntegral,
            "Higher temperature and pressure must shorten ignition delay");
    auto heptane = gasMixture<0>(900);
    heptane.evolveThermodynamics(0.0001, 900, 3000);
    require(heptane.flameIgnited, "ON zero must have a finite positive ignition delay");

    auto almostIgnited = gasMixture<100>(900);
    almostIgnited.autoignitionIntegral = 0.99;
    almostIgnited.evolveThermodynamics(0.0001, 900, 3000);
    const double burnTime = 0.0001 - 0.01 * delay;
    near(almostIgnited.gasFuelFraction, 0.05 * std::exp(-burnTime / 0.002), 1e-14,
         "Fuel must burn only during the part of the timestep after ignition");
}

void noUncommandedCombustion() {
    auto cold = gasMixture<95>(300);
    cold.evolveThermodynamics(0.1, 300, 101.325);
    near(cold.gasFuelFraction, 0.05, 0, "Cold unignited fuel must not burn");
    require(cold.autoignitionIntegral == 0 && !cold.flameIgnited,
            "Cold fuel must not accumulate autoignition progress");
    FuelComposition<double> noOxygen;
    noOxygen.gasFuelFraction = 1;
    noOxygen.gasFuelTemperature_Kelvin = 1200;
    noOxygen.evolveThermodynamics(0.01, 1200, 3000, true);
    near(noOxygen.gasFuelFraction, 1, 0, "Fuel without oxygen must not burn, even with a spark");
    require(noOxygen.exhaustGasFraction == 0, "Fuel alone cannot create exhaust");
}

void timestepConsistencyAndFloat() {
    auto single = gasMixture<95>(900);
    auto divided = single;
    single.evolveThermodynamics(0.004, 900, 3000, true);
    for (int step = 0; step < 40; ++step) {
        divided.evolveThermodynamics(0.0001, 900, 3000, step == 0);
    }
    near(single.gasFuelFraction, divided.gasFuelFraction, 1e-8,
         "Subdividing a timestep must preserve fuel consumption");
    near(single.exhaustGasTemperature_Kelvin, divided.exhaustGasTemperature_Kelvin,
         0.1, "Subdividing a timestep must preserve heat release");

    FuelComposition<float> fuel;
    fuel.gasFuelFraction = 0.05f;
    fuel.oxygenFraction = 0.22f;
    fuel.inertGasFraction = 0.73f;
    for (int step = 0; step < 100; ++step) {
        fuel.evolveThermodynamics(0.001f, Constants::roomTemperature_Kelvin, 101.325f, step == 0);
    }
    near(totalMass(fuel), 1, 64 * std::numeric_limits<float>::epsilon(),
         "Float integration must conserve mass over repeated calls");
    require(std::isfinite(fuel.exhaustGasTemperature_Kelvin), "Float temperatures must remain finite");
}

void invalidInputsAndNoOps() {
    auto fuel = gasMixture<95>(300);
    fuel.evolveThermodynamics(0, 300, 101.325, true);
    require(!fuel.flameIgnited && fuel.gasFuelFraction == 0.05,
            "A zero timestep must not mutate state or latch a spark");
    FuelComposition<double> empty;
    empty.evolveThermodynamics(0.01, 400, 101.325, true);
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
    rejects([&] { fuel.evolveThermodynamics(-1, 300, 101.325); });
    rejects([&] { fuel.evolveThermodynamics(11, 300, 101.325); });
    rejects([&] { fuel.evolveThermodynamics(0.01, 0, 101.325); });
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 0); });
    rejects([&] { fuel.evolveThermodynamics(std::numeric_limits<double>::quiet_NaN(), 300, 101.325); });
    rejects([&] { fuel.evolveThermodynamics(0.01, std::numeric_limits<double>::infinity(), 101.325); });
    fuel.oxygenFraction = -1;
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 101.325); });
    require(fuel.gasFuelFraction == 0.05 && fuel.oxygenFraction == -1,
            "Rejected input must not partially mutate the parcel");
    fuel.oxygenFraction = 0.1;
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 101.325); });
    fuel.oxygenFraction = 0.22;
    fuel.gasFuelTemperature_Kelvin = -10;
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 101.325); });
    fuel.gasFuelTemperature_Kelvin = 300;
    fuel.autoignitionIntegral = 2;
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 101.325); });
    fuel.autoignitionIntegral = 0;
    fuel.gasFuelTemperature_Kelvin = std::numeric_limits<double>::max();
    bool numericalFailure = false;
    try {
        fuel.evolveThermodynamics(0.01, 300, 101.325);
    } catch (const std::runtime_error&) {
        numericalFailure = true;
    }
    require(numericalFailure, "Nonfinite numerical results must be surfaced explicitly");
    require(fuel.gasFuelFraction == 0.05
            && fuel.gasFuelTemperature_Kelvin == std::numeric_limits<double>::max(),
            "Numerical failure must leave the original state unchanged");
}

void pressureAndConstantVolumeCombustion() {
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

    auto fuel = gasMixture<100>(400);
    fuel.mass_kg = 0.0005;
    const double initialEnergy = fuel.getInternalEnergy_J();
    const double initialPressure = fuel.getPressure_kPa(0.0005);
    const double work = fuel.evolveInVolume(0.0001, 400, 0.0005, 0.0005, true, 0);
    const double burned = 0.05 - fuel.gasFuelFraction;
    near(work, 0, 0, "A rigid chamber must perform no boundary work");
    near(fuel.getInternalEnergy_J(), initialEnergy + fuel.mass_kg * burned * 44300000,
         1e-10, "Constant-volume combustion must conserve internal plus chemical energy");
    require(fuel.getPressure_kPa(0.0005) > initialPressure && fuel.getTemperature_Kelvin() > 400,
            "Combustion in a rigid chamber must raise temperature and pressure");
    near(totalMass(fuel), 1, 1e-14, "Volume-based combustion must conserve mass");
}

void adiabaticWorkAndVolumePhaseChange() {
    FuelComposition<double> nitrogen;
    nitrogen.inertGasFraction = 1;
    nitrogen.oxidizerTemperature_Kelvin = 500;
    nitrogen.mass_kg = 0.001;
    const double gasConstant = 8314.462618 / 28.0134;
    const double cv = 1040 - gasConstant;
    const double initialEnergy = nitrogen.getInternalEnergy_J();
    const double initialPressure = nitrogen.getPressure_kPa(0.0005);
    const double expectedTemperature = 500 * std::pow(0.5, gasConstant / cv);
    const double work = nitrogen.evolveInVolume(0.002, Constants::roomTemperature_Kelvin, 0.0005, 0.001, false, 0);
    near(nitrogen.getTemperature_Kelvin(), expectedTemperature, 1e-10,
         "Adiabatic expansion must follow T*V^(gamma-1)=constant");
    near(nitrogen.getPressure_kPa(0.001), initialPressure * std::pow(0.5, 1040 / cv), 1e-10,
         "Adiabatic pressure must follow P*V^gamma=constant");
    near(work, nitrogen.mass_kg * cv * (500 - expectedTemperature), 1e-10,
         "Expansion work must equal the lost internal energy");
    near(nitrogen.getInternalEnergy_J() + work, initialEnergy, 1e-10,
         "The closed parcel must satisfy the first law");
    require(work > 0, "Expansion must produce positive work");
    const double compressionWork = nitrogen.evolveInVolume(0.002, Constants::roomTemperature_Kelvin, 0.001, 0.0005, false, 0);
    near(nitrogen.getTemperature_Kelvin(), 500, 1e-10, "Reversible compression must restore temperature");
    near(work + compressionWork, 0, 1e-10, "A reversed adiabatic path must restore the work");
    require(compressionWork < 0, "Compression must require work");

    auto burning = gasMixture<100>(400);
    burning.mass_kg = 0.0005;
    const double combustionEnergy = burning.getInternalEnergy_J();
    const double combustionWork = burning.evolveInVolume(0.001, 400, 0.0005, 0.00075, true, 0);
    const double chemicalHeat = burning.mass_kg * (0.05 - burning.gasFuelFraction) * 44300000;
    near(burning.getInternalEnergy_J() + combustionWork, combustionEnergy + chemicalHeat,
         1e-9, "Simultaneous combustion and expansion must satisfy the first law");
    require(combustionWork > 0 && burning.getPressure_kPa(0.00075) > 0,
            "An expanding burning charge must produce usable positive boundary work");

    FuelComposition<double> liquid;
    liquid.octaneRating = 100;
    liquid.liquidFuelFraction = 0.1;
    liquid.inertGasFraction = 0.9;
    liquid.mass_kg = 0.001;
    liquid.liquidFuelTemperature_Kelvin = liquid.oxidizerTemperature_Kelvin = 350;
    const double energy = liquid.getInternalEnergy_J();
    liquid.evolveInVolume(0.0001, 350, 0.001, 0.001, false, 0);
    require(liquid.vaporisedFuelFraction > 0 && liquid.getTemperature_Kelvin() < 350,
            "Evaporation into a chamber must cool the parcel");
    near(liquid.getInternalEnergy_J(), energy, 1e-10,
         "Rigid adiabatic phase change must conserve internal energy");
    liquid.liquidFuelFraction = 1;
    liquid.vaporisedFuelFraction = liquid.inertGasFraction = 0;
    liquid.liquidFuelTemperature_Kelvin = 200;
    liquid.evolveInVolume(0.0001, 200, 0.001, 0.001, false, 0);
    require(liquid.getTemperature_Kelvin() > 0, "Energy-limited vaporization must not produce negative temperature");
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
    auto& donor = donorPipe.getGasVolume();
    auto& receiver = receiverPipe.getGasVolume();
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
    near(transferred, donor.mass_kg - 0.002, 0, "Returned mass must be signed into the bound volume");
    require(donor.getTemperature_Kelvin() < 500 && receiver.getTemperature_Kelvin() > 300,
            "Blowdown must cool the donor and incoming enthalpy must heat the receiver");
    require(donor.getPressure_kPa(0.001) - receiver.getPressure_kPa(0.001) < initialDifference,
            "Exchange must reduce the pressure difference");
    connection.exchangeGas(10);
    near(donor.getPressure_kPa(0.001), receiver.getPressure_kPa(0.001), 1e-9,
         "A long exchange must approach equal pressure without overshooting");
    require(donor.getPressure_kPa(0.001) >= receiver.getPressure_kPa(0.001),
            "The equilibrium limiter must not reverse the pressure difference");
    near(donor.getInternalEnergy_J() + receiver.getInternalEnergy_J(), totalEnergy, 1e-9,
         "Long pressure equalization must conserve energy");
    require(donor.mass_kg > 0 && receiver.mass_kg > 0, "Exchange cannot overdraw a gas volume");

    PipeComponent<double> liquidPipe;
    auto& liquid = liquidPipe.getGasVolume();
    liquid.liquidFuelFraction = 0.4;
    liquid.inertGasFraction = 0.6;
    liquid.mass_kg = 0.001;
    PipeComponent<double> vacuumPipe;
    auto& vacuum = vacuumPipe.getGasVolume();
    GasConnection<double> liquidConnection(liquidPipe, vacuumPipe, 0.000001);
    liquidConnection.exchangeGas(0.001);
    near(liquid.mass_kg * liquid.liquidFuelFraction, 0.0004, 1e-18,
         "Pressure-driven gas exchange must retain liquid in its original volume");
    require(vacuum.mass_kg > 0 && vacuum.liquidFuelFraction == 0,
            "A vacuum may fill with gas but must not receive liquid");
    near(totalMass(vacuum), 1, 1e-14, "A filled vacuum must have normalized composition");

    liquid = {};
    liquid.liquidFuelFraction = 0.9;
    liquid.inertGasFraction = 0.1;
    liquid.mass_kg = 0.001;
    liquid.oxidizerTemperature_Kelvin = 1000;
    PipeComponent<double> gasPipe(nitrogenVolume(0.00028, 300));
    auto& gas = gasPipe.getGasVolume();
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
    auto& source = sourcePipe.getGasVolume();
    auto& vacuum = vacuumPipe.getGasVolume();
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
    auto& upstream = upstreamPipe.getGasVolume();
    auto& downstream = downstreamPipe.getGasVolume();
    GasConnection<double> choked(upstreamPipe, downstreamPipe, 0.000001);
    near(-choked.exchangeGas(0.000001), chokedMass, 1e-18,
         "Choked flow must be insensitive to downstream pressure below the critical ratio");
    upstream = initial;
    downstream = nitrogenVolume(0.0018, 300);
    GasConnection<double> subsonic(upstreamPipe, downstreamPipe, 0.000001);
    const double subsonicMass = -subsonic.exchangeGas(0.000001);
    require(subsonicMass > 0 && subsonicMass < chokedMass,
            "Subsonic flow near equal pressure must be smaller than choked flow");

    upstream = initial;
    downstream = {};
    GasConnection<double> larger(upstreamPipe, downstreamPipe, 0.000002);
    near(-larger.exchangeGas(0.000001), 2 * chokedMass, 1e-18,
         "Opening area must control exchanged mass");
    upstream = initial;
    downstream = {};
    GasConnection<double> reverse(downstreamPipe, upstreamPipe, 0.000001);
    near(reverse.exchangeGas(0.000001), chokedMass, 1e-18,
         "Flow must reverse automatically when the other volume has higher pressure");
    near(upstream.mass_kg, source.mass_kg, 1e-18, "Call orientation must not change donor evolution");
    near(downstream.getInternalEnergy_J(), vacuum.getInternalEnergy_J(), 1e-12,
         "Call orientation must not change received flow energy");
    upstream = initial;
    downstream = {};
    GasConnection<double> restricted(upstreamPipe, downstreamPipe, 0.000001, 0.35);
    near(-restricted.exchangeGas(0.000001), chokedMass / 2, 1e-18,
         "Discharge coefficient must scale the exchanged mass");

    upstream = initial;
    downstream = nitrogenVolume(0.0005, 300);
    PipeComponent<double> dividedUpstreamPipe(upstream);
    PipeComponent<double> dividedDownstreamPipe(downstream);
    auto& dividedUpstream = dividedUpstreamPipe.getGasVolume();
    auto& dividedDownstream = dividedDownstreamPipe.getGasVolume();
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
    hot.evolveInVolume(0.0001, 900, 0.001, 0.001, false, 0);
    near(hot.mass_kg, mass, 0, "Thermodynamic evolution must not exchange gas");
    require(hot.exhaustGasFraction > 0, "Combustion must run only when thermodynamics are advanced");

    PipeComponent<double> firstPipe(nitrogenVolume(0.001, 600));
    PipeComponent<double> secondPipe(nitrogenVolume(0.002, 300));
    auto& first = firstPipe.getGasVolume();
    auto& second = secondPipe.getGasVolume();
    GasConnection<double> equal(firstPipe, secondPipe, 0.00001);
    near(equal.exchangeGas(1), 0, 0, "Equal-pressure volumes must not advect gas");
    near(first.oxidizerTemperature_Kelvin, 600, 0, "Equal-pressure exchange must not conduct heat");
    GasConnection<double> closed(firstPipe, secondPipe, 0);
    second.mass_kg /= 2;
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
    floatConnection.exchangeGas(1);
    floatDonor = floatDonorPipe.getComposition();
    floatReceiver = floatReceiverPipe.getComposition();
    near(floatDonor.mass_kg + floatReceiver.mass_kg, 0.0021, 5e-9,
         "Float pressure equalization must conserve mass");
    near(floatDonor.getInternalEnergy_J() + floatReceiver.getInternalEnergy_J(), energy, 0.001,
         "Float pressure equalization must conserve energy");
    near(floatDonor.getPressure_kPa(0.001f), floatReceiver.getPressure_kPa(0.001f), 0.002,
         "Float pressure equalization must not oscillate around equilibrium");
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
    auto& fuel = fuelPipe.getGasVolume();
    require(fuel.getPressure_kPa(0.001) == 0, "An empty parcel must have zero pressure");
    fuel.inertGasFraction = 1;
    rejects([&] { fuel.getPressure_kPa(0.001); });
    fuel.mass_kg = 0.001;
    const double energy = fuel.getInternalEnergy_J();
    rejects([&] { fuel.evolveInVolume(0.001, 300, 0.001, 0); });
    rejects([&] { fuel.evolveInVolume(0, 300, 0.001, 0.002); });
    rejects([&] { fuel.evolveInVolume(0.001, 300, 0.001, 0.001, false, -1); });
    PipeComponent<double> emptyPipe;
    auto& empty = emptyPipe.getGasVolume();
    GasConnection<double> connection(fuelPipe, emptyPipe, 0.000001);
    rejects([&] { connection.exchangeGas(-0.002); });
    rejects([&] { connection.exchangeGas(std::numeric_limits<double>::infinity()); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, fuelPipe, 0.000001); });
    empty.mass_kg = 0.001;
    rejects([&] { connection.exchangeGas(0.001); });
    empty.mass_kg = 0;
    rejects([&] { GasConnection<double> invalid(fuelPipe, emptyPipe, -1); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, emptyPipe, 0.000001, 1.1); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, emptyPipe, 0.000001, std::numeric_limits<double>::quiet_NaN()); });
    fuel.octaneRating = 101;
    rejects([&] { fuel.getPressure_kPa(0.001); });
    rejects([&] { fuel.evolveThermodynamics(0.001, 300, 101.325); });
    fuel.octaneRating = 95;
    auto differentFuel = gasMixture<100>(300);
    differentFuel.mass_kg = 0.002;
    empty = differentFuel;
    rejects([&] { connection.exchangeGas(0.001); });
    near(fuel.mass_kg, 0.001, 0, "Rejected gas exchange must not change mass");
    near(fuel.getInternalEnergy_J(), energy, 0, "Rejected operations must not change energy");
}

void pressureIntegrationAndFloat() {
    auto charge = gasMixture<100>(Constants::roomTemperature_Kelvin);
    charge.mass_kg = 0.0005;
    CombustionEngine<double> engine(charge, Constants::roomTemperature_Kelvin, 0.0005);
    const double before = engine.getExhaustPressure(0);
    engine.evolveState(0.001, true);
    require(engine.getExhaustPressure(0) > before,
            "Engine pressure must expose the evolved parcel pressure");
    require(engine.getExhaustComposition().octaneRating == 100,
            "Engine and pipe integration must preserve runtime octane");
    FuelComposition<double> air;
    air.oxygenFraction = 0.23;
    air.inertGasFraction = 0.77;
    air.mass_kg = 0.02;
    PipeComponent<double> airPipe(air);
    auto& pipe = engine.getExhaustPipe(0);
    const double initialMass = pipe.getComposition().mass_kg;
    auto inlet = pipe.connectGas(airPipe, 0.000001);
    const double received = inlet.exchangeGas(0.001);
    require(received > 0, "A higher-pressure connected volume must supply the pipe");
    near(pipe.getComposition().mass_kg, initialMass + received, 1e-18,
         "A pipe connection must update its actual gas volume");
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

    FuelComposition<float> fuel;
    fuel.gasFuelFraction = 0.05f;
    fuel.oxygenFraction = 0.22f;
    fuel.inertGasFraction = 0.73f;
    fuel.mass_kg = 0.0005f;
    for (int step = 0; step < 100; ++step) {
        fuel.evolveInVolume(0.0001f, Constants::roomTemperature_Kelvin, 0.0005f, 0.0005f, step == 0, 0);
    }

    require(std::isfinite(fuel.getPressure_kPa(0.0005f)) && fuel.getPressure_kPa(0.0005f) > 500,
            "Float volume evolution must produce a finite combustion pressure rise");
    near(totalMass(fuel), 1, 64 * std::numeric_limits<float>::epsilon(),
         "Float volume evolution must conserve parcel mass");
}

void componentVolumeControlsPressureAndWork() {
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
    const double expansionWork = component.evolveInVolume(0.002, 0.002, false, 0);
    near(component.getPressure_kPa(), initialPressure * std::pow(0.5, 1040 / cv), 1e-10,
         "Component expansion must update volume and adiabatic pressure together");
    near(component.getComposition().getInternalEnergy_J() + expansionWork, initialEnergy, 1e-10,
         "Component boundary work must conserve internal energy");
    const double compressionWork = component.evolveInVolume(0.002, 0.001, false, 0);
    near(expansionWork + compressionWork, 0, 1e-10,
         "Compression must reverse expansion work");
    near(component.getTemperature_Kelvin(), 500, 1e-10,
         "Reversible component compression must restore temperature");

    for (const double invalidVolume : {0.0, -0.001, std::numeric_limits<double>::infinity()}) {
        bool rejected = false;
        try {
            PipeComponent<double> invalid(charge, 500, invalidVolume);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "A component must reject invalid initial geometry");
        rejected = false;
        try {
            component.evolveInVolume(0.001, invalidVolume);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected && component.getVolume_m3() == 0.001,
                "Invalid volume changes must leave component geometry unchanged");
        near(component.getComposition().getInternalEnergy_J(), initialEnergy, 1e-10,
             "Invalid volume changes must leave the mixture unchanged");
    }
    bool rejected = false;
    try {
        component.evolveInVolume(0, 0.002);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && component.getVolume_m3() == 0.001,
            "A zero timestep cannot change component volume");

    component.evolveInVolume(0.002, 0.002, false, 0);
    otherPipe.getGasVolume() = nitrogenVolume(0.001, component.getTemperature_Kelvin());
    near(port.exchangeGas(0.001), 0, 1e-18,
         "An existing connection must use the component's current volume");
    otherPipe.evolveInVolume(0.001, 0.004, false, 0);
    require(port.exchangeGas(0.001) < 0,
            "Gas exchange must use the receiving component's distinct volume");
    near(component.getVolume_m3(), 0.002, 0, "Gas transfer must not change component geometry");
    near(component.getComposition().mass_kg + otherPipe.getComposition().mass_kg, 0.002, 1e-17,
         "Unequal-volume exchange must conserve mass");

    PipeComponent<double> vacuum;
    near(vacuum.evolveInVolume(0.001, 0.002), 0, 0,
         "Expanding a vacuum must perform no boundary work");
    near(vacuum.getVolume_m3(), 0.002, 0, "An empty component must retain its updated volume");

    CombustionEngine<double> engine(charge, 500, 0.001);
    engine.getExhaustPipe(1).evolveInVolume(0.002, 0.002, false, 0);
    engine.connectExhaustPipes(0, 1, 0.000001);
    engine.exchangeGas(0.001);
    require(engine.getPipeConnectionFlowRate(0) > 0,
            "Engine exchange must use component geometry, not just mixture mass");
    near(engine.getExhaustPipe(0).getVolume_m3(), 0.001, 0,
         "Engine exchange must preserve the first component's volume");
    near(engine.getExhaustPipe(1).getVolume_m3(), 0.002, 0,
         "Engine exchange must preserve the second component's updated volume");
}

void engineConnectionsSurviveCopiesAndExchange() {
    CombustionEngine<double> original(nitrogenVolume(0.001, 300));
    original.getExhaustPipe(1).getGasVolume().mass_kg = 0.0005;
    original.connectExhaustPipes(0, 1, 0.000001);
    auto* first = &original.getExhaustPipe(0);
    auto* second = &original.getExhaustPipe(1);
    const auto* link = &original.getGasConnection(0);
    original.exchangeGas(0.001);
    require(&original.getGasConnection(0) == link
            && &original.getGasConnection(0).getFirstComponent() == first
            && &original.getGasConnection(0).getSecondComponent() == second,
            "Engine exchange must preserve the connection's component identities");
    const double originalMass = first->getComposition().mass_kg;
    const double originalRate = original.getPipeConnectionFlowRate(0);

    auto copied = original;
    CombustionEngine<double> assigned;
    assigned = original;
    auto moved = std::move(copied);
    CombustionEngine<double> moveAssigned;
    moveAssigned = std::move(assigned);
    for (auto* engine : {&moved, &moveAssigned}) {
        require(&engine->getGasConnection(0).getFirstComponent() == &engine->getExhaustPipe(0)
                && &engine->getGasConnection(0).getSecondComponent() == &engine->getExhaustPipe(1),
                "Copied and moved connections must bind their own engine's components");
        near(engine->getPipeConnectionFlowRate(0), originalRate, 0,
             "Copying and moving an engine must preserve connection diagnostics");
        engine->getExhaustPipe(1).getGasVolume().mass_kg = 0.002;
        engine->exchangeGas(0.001);
        require(engine->getPipeConnectionFlowRate(0) < 0,
                "A copied engine must exchange using its own component state");
    }
    near(first->getComposition().mass_kg, originalMass, 0,
         "Copy exchange must not modify the original engine's components");
    near(original.getPipeConnectionFlowRate(0), originalRate, 0,
         "Copy exchange must not modify the original engine's flow diagnostics");

    original.connectExhaustPipes(1, 2, 0.000001);
    original.getExhaustPipe(2).getGasVolume().octaneRating = 101;
    bool rejected = false;
    try {
        original.exchangeGas(0.001);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "An invalid later link must reject the engine exchange");
    near(first->getComposition().mass_kg, originalMass, 0,
         "A failed engine exchange must leave component state unchanged");
    near(original.getPipeConnectionFlowRate(0), originalRate, 0,
         "A failed engine exchange must leave stored connection rates unchanged");
}

void networkExchangePrecedesThermodynamics() {
    auto charge = gasMixture<95>(Constants::roomTemperature_Kelvin);
    charge.mass_kg = 0.001;
    CombustionEngine<double> engine(charge);
    engine.getExhaustPipe(1).getGasVolume().mass_kg = 0.0005;
    engine.connectExhaustPipes(0, 1, 0.000001);
    engine.exchangeGas(0.001);
    const double firstMass = engine.getExhaustPipe(0).getComposition().mass_kg;
    const double secondMass = engine.getExhaustPipe(1).getComposition().mass_kg;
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
    near(engine.getExhaustPipe(2).getComposition().mass_kg, 0.001, 0,
         "Unconnected components must not exchange gas");
    require(engine.getExhaustComposition().exhaustGasFraction == 0,
            "The engine exchange phase must not evolve combustion");
    engine.getExhaustPipe(0).getGasVolume().mass_kg = 0.0001;
    engine.getExhaustPipe(1).getGasVolume().mass_kg = 0.0014;
    engine.exchangeGas(0.001);
    require(engine.getPipeConnectionFlowRate(0) < 0,
            "A negative pipe connection rate must flow from the second pipe to the first");
    const double firstMassAfterReverse = engine.getExhaustPipe(0).getComposition().mass_kg;
    const double secondMassAfterReverse = engine.getExhaustPipe(1).getComposition().mass_kg;
    engine.evolveThermodynamics(0.001, true);
    near(engine.getExhaustPipe(0).getComposition().mass_kg, firstMassAfterReverse, 0,
         "The engine thermodynamic phase must not exchange gas");
    near(engine.getExhaustPipe(1).getComposition().mass_kg, secondMassAfterReverse, 0,
         "All network component masses must remain fixed during thermodynamics");
    require(engine.getExhaustComposition().exhaustGasFraction > 0,
            "The separate thermodynamic phase must evolve combustion");
    const double firstMassBeforeFailure = engine.getExhaustPipe(0).getComposition().mass_kg;
    const double secondMassBeforeFailure = engine.getExhaustPipe(1).getComposition().mass_kg;
    engine.connectExhaustPipes(1, 2, 0.000001);
    engine.getExhaustPipe(2).getGasVolume().octaneRating = 101;
    bool rejected = false;
    try {
        engine.exchangeGas(0.001);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && engine.getExhaustPipe(0).getComposition().mass_kg == firstMassBeforeFailure
            && engine.getExhaustPipe(1).getComposition().mass_kg == secondMassBeforeFailure,
            "Failure at a later connection must not partially commit the engine exchange phase");
}
}

int main() {
    const std::array tests = {
        phaseChangeConservesEnergy, heatExchangeAndMixing, combustionConservesMassAndEnergy,
        vaporAndGasBothBurn, ignitionDependsOnOctanePressureAndTemperature,
        noUncommandedCombustion, timestepConsistencyAndFloat, invalidInputsAndNoOps,
        pressureAndConstantVolumeCombustion, adiabaticWorkAndVolumePhaseChange,
        pressureDrivenExchangeConservesState, connectionFlowLawAndDirection,
        exchangeIsIndependentOfThermodynamics, invalidParcelInputs,
        pressureIntegrationAndFloat, componentVolumeControlsPressureAndWork,
        engineConnectionsSurviveCopiesAndExchange, networkExchangePrecedesThermodynamics};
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
