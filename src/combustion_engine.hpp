#pragma once
#include <vector>
#include "exhaust_pipe.hpp"
#include "constants.hpp"

/*
    Represents a generic combustion engine with exhaust pipes and a crankshaft.
    Provides methods to access exhaust properties and crankshaft speed.
*/
template<class T>
class CombustionEngine {

public:
    explicit CombustionEngine(const FuelComposition<T>& initialComposition = {},
                              T wallTemperature_Kelvin = T(Constants::roomTemperature_Kelvin))
        : exhaustPipes(4, ExhaustPipe<T>(initialComposition, wallTemperature_Kelvin)) {}

    T getExhaustTemperature() { return exhaustPipes[0].getTemperature_Kelvin(); }

    T getExhaustPressure(int exhaustPipeId) { return exhaustPipes.at(exhaustPipeId).getPressure_kPa(); }

    T getExhaustFlowRate(int exhaustPipeId) { return exhaustPipes.at(exhaustPipeId).getMassFlowRate_kg_s(); }

    FuelComposition<T> getExhaustComposition() { return exhaustPipes[0].getComposition(); }

    T getCranckshaftSpeed_rad_s() { return cranckshaftSpeed_rad_s; }

    ExhaustPipe<T>& getExhaustPipe(std::size_t exhaustPipeId) {
        return exhaustPipes.at(exhaustPipeId);
    }

    void connectExhaustPipes(std::size_t first, std::size_t second,
                             T openingArea_m2, T dischargeCoefficient = T(0.7)) {
        if (first == second) {
            throw std::invalid_argument("A gas connection must join two different pipes");
        }
        exhaustPipes.at(first).connectGas(openingArea_m2, dischargeCoefficient);
        exhaustPipes.at(second);
        connections.push_back({first, second, openingArea_m2, dischargeCoefficient});
    }

    void exchangeGas(T timeStep) {
        if (!std::isfinite(timeStep) || timeStep < T(0) || timeStep > T(10)) {
            throw std::invalid_argument("Invalid engine gas exchange timestep");
        }
        if (timeStep == T(0)) {
            return;
        }
        auto next = exhaustPipes;
        for (const auto& connection : connections) {
            auto port = next[connection.first].connectGas(connection.area_m2, connection.dischargeCoefficient);
            port.exchangeGas(timeStep, next[connection.second].getGasVolume());
        }
        for (std::size_t i = 0; i < next.size(); ++i) {
            const T rate =
                (next[i].getGasVolume().mass_kg - exhaustPipes[i].getGasVolume().mass_kg) / timeStep;
            if (!std::isfinite(rate)) {
                throw std::runtime_error("Net component gas flow is not representable");
            }
            next[i].getGasVolume().massFlowRate_kg_s = rate;
        }
        exhaustPipes = next;
    }

    void evolveThermodynamics(T timeStep, bool spark = false) {
        auto next = exhaustPipes;
        for (auto& pipe : next) {
            pipe.evolveInVolume(timeStep, spark);
        }
        exhaustPipes = next;
    }

    void evolveState(T timeStep, bool spark = false) {
        exchangeGas(timeStep);
        evolveThermodynamics(timeStep, spark);
    }

    private:
    struct PipeConnection {
        std::size_t first;
        std::size_t second;
        T area_m2;
        T dischargeCoefficient;
    };
    std::vector<ExhaustPipe<T>> exhaustPipes;
    std::vector<PipeConnection> connections;
    T cranckshaftSpeed_rad_s = T();

};
