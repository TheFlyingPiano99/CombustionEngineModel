#pragma once
#include <algorithm>
#include <utility>
#include <vector>
#include "pipe_component.hpp"
#include "constants.hpp"

/*
    Represents a generic combustion engine with exhaust pipes and a crankshaft.
    Provides methods to access exhaust properties and crankshaft speed.
*/
template<class T>
class CombustionEngine {

public:
    explicit CombustionEngine(const FuelComposition<T>& initialComposition = {},
                              T wallTemperature_Kelvin = T(Constants::roomTemperature_Kelvin),
                              T initialVolume_m3 = T(0.001))
        : exhaustPipes(4, PipeComponent<T>(initialComposition, wallTemperature_Kelvin, initialVolume_m3)) {}

    CombustionEngine(const CombustionEngine& other)
        : exhaustPipes(other.exhaustPipes), connections(other.connections),
          cranckshaftSpeed_rad_s(other.cranckshaftSpeed_rad_s) {
        for (auto& connection : connections) {
            connection.firstComponent = &exhaustPipes[connection.firstComponent - other.exhaustPipes.data()];
            connection.secondComponent = &exhaustPipes[connection.secondComponent - other.exhaustPipes.data()];
        }
    }

    CombustionEngine& operator=(const CombustionEngine& other) {
        CombustionEngine copy(other);
        exhaustPipes.swap(copy.exhaustPipes);
        connections.swap(copy.connections);
        std::swap(cranckshaftSpeed_rad_s, copy.cranckshaftSpeed_rad_s);
        return *this;
    }

    CombustionEngine(CombustionEngine&&) noexcept = default;
    CombustionEngine& operator=(CombustionEngine&&) noexcept = default;

    T getExhaustTemperature() { return exhaustPipes[0].getTemperature_Kelvin(); }

    T getExhaustPressure(int exhaustPipeId) { return exhaustPipes.at(exhaustPipeId).getPressure_kPa(); }

    T getExhaustFlowRate(int exhaustPipeId) {
        const auto pipeId = static_cast<std::size_t>(exhaustPipeId);
        if (exhaustPipeId < 0) {
            throw std::out_of_range("Exhaust pipe index is out of range");
        }
        const auto& pipe = exhaustPipes.at(pipeId);
        T netInflow = T(0);
        for (const auto& connection : connections) {
            if (&connection.getFirstComponent() == &pipe) {
                netInflow -= connection.getMassFlowRate_kg_s();
            }
            if (&connection.getSecondComponent() == &pipe) {
                netInflow += connection.getMassFlowRate_kg_s();
            }
        }
        return netInflow;
    }

    T getPipeConnectionFlowRate(std::size_t connectionId) const {
        return connections.at(connectionId).getMassFlowRate_kg_s();
    }

    const GasConnection<T>& getGasConnection(std::size_t connectionId) const {
        return connections.at(connectionId);
    }

    FuelComposition<T> getExhaustComposition() { return exhaustPipes[0].getComposition(); }

    T getCranckshaftSpeed_rad_s() { return cranckshaftSpeed_rad_s; }

    PipeComponent<T>& getExhaustPipe(std::size_t exhaustPipeId) {
        return exhaustPipes.at(exhaustPipeId);
    }

    void connectExhaustPipes(std::size_t first, std::size_t second,
                             T openingArea_m2, T dischargeCoefficient = T(0.7)) {
        if (first == second) {
            throw std::invalid_argument("A gas connection must join two different pipes");
        }
        connections.emplace_back(exhaustPipes.at(first), exhaustPipes.at(second),
                                 openingArea_m2, dischargeCoefficient);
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
            auto* first = connection.firstComponent;
            auto* second = connection.secondComponent;
            connection.firstComponent = &updatedPipes[first - exhaustPipes.data()];
            connection.secondComponent = &updatedPipes[second - exhaustPipes.data()];
            connection.exchangeGas(timeStep_s);
            connection.firstComponent = first;
            connection.secondComponent = second;
        }
        // Preserve component addresses held by connections and callers.
        std::copy(updatedPipes.begin(), updatedPipes.end(), exhaustPipes.begin());
        std::copy(updatedConnections.begin(), updatedConnections.end(), connections.begin());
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
    std::vector<PipeComponent<T>> exhaustPipes;
    std::vector<GasConnection<T>> connections;
    T cranckshaftSpeed_rad_s = T();

};
