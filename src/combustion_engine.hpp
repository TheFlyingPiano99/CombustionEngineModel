#pragma once
#include <utility>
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

    T getExhaustFlowRate(int exhaustPipeId) {
        const auto pipeId = static_cast<std::size_t>(exhaustPipeId);
        if (exhaustPipeId < 0) {
            throw std::out_of_range("Exhaust pipe index is out of range");
        }
        static_cast<void>(exhaustPipes.at(pipeId));
        T netInflow = T(0);
        for (const auto& connection : connections) {
            if (connection.first == pipeId) {
                netInflow -= connection.massFlowRate_kg_s;
            }
            if (connection.second == pipeId) {
                netInflow += connection.massFlowRate_kg_s;
            }
        }
        return netInflow;
    }

    T getPipeConnectionFlowRate(std::size_t connectionId) const {
        return connections.at(connectionId).massFlowRate_kg_s;
    }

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
        static_cast<void>(exhaustPipes.at(first).connectGas(openingArea_m2, dischargeCoefficient));
        static_cast<void>(exhaustPipes.at(second));
        connections.push_back({first, second, openingArea_m2, dischargeCoefficient});
    }

    void exchangeGas(T timeStep_s) {
        if (!std::isfinite(timeStep_s) || timeStep_s < T(0) || timeStep_s > T(10)) {
            throw std::invalid_argument("Invalid engine gas exchange timestep");
        }
        if (timeStep_s == T(0)) {
            return;
        }
        auto updatedPipes = exhaustPipes;
        auto updatedConnections = connections;
        for (auto& connection : updatedConnections) {
            auto port = updatedPipes[connection.first].connectGas(connection.area_m2, connection.dischargeCoefficient);
            const T receivedByFirst =
                port.exchangeGas(timeStep_s, updatedPipes[connection.second].getGasVolume());
            connection.massFlowRate_kg_s = -receivedByFirst / timeStep_s;
            if (!std::isfinite(connection.massFlowRate_kg_s)) {
                throw std::runtime_error("Pipe connection flow is not representable");
            }
        }
        exhaustPipes = std::move(updatedPipes);
        connections = std::move(updatedConnections);
    }

    void evolveThermodynamics(T timeStep_s, bool spark = false) {
        for (auto& pipe : exhaustPipes) {
            pipe.evolveInVolume(timeStep_s, spark);
        }
    }

    void evolveState(T timeStep_s, bool spark = false) {
        exchangeGas(timeStep_s);
        evolveThermodynamics(timeStep_s, spark);
    }

    private:
    struct PipeConnection {
        std::size_t first;  // Index of the first connected component
        std::size_t second; // Index of the second connected component
        T area_m2;
        T dischargeCoefficient;
        T massFlowRate_kg_s = T(0);
    };
    std::vector<ExhaustPipe<T>> exhaustPipes;
    std::vector<PipeConnection> connections;
    T cranckshaftSpeed_rad_s = T();

};
