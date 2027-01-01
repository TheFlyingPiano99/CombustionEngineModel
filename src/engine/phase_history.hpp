#pragma once
#include "gas/exchange_network.hpp"
#include <cstdint>

namespace SimulatorSandbox {

namespace cycle {
// A rolling two-cycle phase average. Fold by TWO cycles even when one
// appears sufficient. A missed burn changes the following scavenging
// stroke. Separate revolutions then remain on separate branches.
template<class T>
class PhaseHistory {
    using Bin = std::int64_t;
    using Flow = typename DuctPhase<T>::Flow;
    static constexpr Bin samples = 128, window = 2*samples;
    struct Sample {
        double angle{}, speed{}, burned{}, previousBurn{};
        Parcel<T> charge;
        std::vector<T> pressures;
        std::vector<Parcel<T>> last, mean;
        std::vector<Flow> total, rate, meanRate;
    };
    std::vector<Sample> frames;
    Bin latest{}, count{}, matches{}, checked{};
    double spacing{};
    bool reduced{};
    static std::size_t slot(Bin i) { return std::size_t((i%window+window)%window); }
    Bin index(double angle) const { return Bin(std::floor(angle/spacing)); }
    static bool close(double a, double b, double tolerance) {
        return std::abs(a-b) <= tolerance*std::max(std::abs(a),std::abs(b));
    }
public:
    enum class Rejection { none, changed, speed, interval, inventory, pressure, field };
    Rejection lastRejection{};
    static constexpr double sampleSpacing(double period) { return period/samples; }
    explicit PhaseHistory(double period) : frames(window), spacing(sampleSpacing(period)) {}
    bool ready() const { return matches >= window; }
    bool usingMean() const { return reduced; }
    bool select(bool requested) {
        if (requested && !reduced && ready()) {
            checked = latest;
            lastRejection = Rejection::none;
        }
        reduced = requested && ready();
        return reduced;
    }
    void invalidate(Rejection reason = Rejection::changed) {
        lastRejection = reason;
        count = matches = 0;
        reduced = false;
    }

    // Only accepted full ticks train the history. Monitor the reduced
    // trajectory independently so drift cannot train its own reference.
    template<class Gas>
    void observe(const Gas& gas, const ExchangeNetwork<T>& net, std::size_t cylinders, double speed) {
        const auto angle = gas.angle();
        const Bin bin = index(angle);
        if (reduced) {
            if (bin == checked) return;
            checked = bin;
            const auto& expected = frames[slot(bin)];
            const auto charge = net.inventory();
            if (!close(charge.mass(),expected.charge.mass(),.02) ||
                std::abs(charge.energy_J-expected.charge.energy_J) > 6000*charge.mass()) invalidate(Rejection::inventory);
            for (std::size_t i = 0; i < cylinders; ++i)
                if (!close(gas.pressure_Pa(i),expected.pressures[i],.12)) invalidate(Rejection::pressure);
            return;
        }
        if (count && bin == latest) return;
        if (count && bin != latest+1) invalidate();
        latest = bin;
        auto& frame = frames[slot(bin)];
        // Only gas-network transfers are replayed. Liquid film and
        // injection inventory evolve independently on the live engine.
        const auto charge = net.inventory();
        bool match = count > window && close(speed,frame.speed,.01) &&
                     close(charge.mass(),frame.charge.mass(),.002) &&
                     std::abs(charge.energy_J-frame.charge.energy_J) <= 600*charge.mass();
        frame.pressures.resize(cylinders);
        for (std::size_t i = 0; i < cylinders; ++i) {
            const T p = gas.pressure_Pa(i);
            match = match && close(p,frame.pressures[i],.08);
            frame.pressures[i] = p;
        }
        // Compare combustion over a whole cycle at a common phase,
        // including zero burn. A cumulative mass never serves as a rate.
        const double burned = gas.totals.burned_kg;
        if (match && slot(bin)%samples == 0) {
            const auto& prev = frames[slot(bin-samples)];
            const double lastBurn = burned-prev.burned;
            match = close(lastBurn,frame.previousBurn,.05);
        }
        frame.previousBurn = count >= samples ? burned-frames[slot(bin-samples)].burned : 0;
        matches = match ? std::min(matches+1,window) : 0;
        frame.speed = speed;
        frame.burned = burned;
        frame.charge = charge;
        frame.angle = angle-bin*spacing;
        const auto& previous = frames[slot(bin-1)];
        const auto& links = net.connections();
        frame.total.resize(links.size());
        frame.rate.resize(links.size());
        frame.meanRate.resize(links.size());
        for (std::size_t i = 0; i < links.size(); ++i) {
            const auto& link = links[i];
            const Flow now{link.signedMass_kg,link.jetImpulse_Ns};
            frame.total[i] = now;
            if (!count) continue;
            const auto& old = previous.total[i];
            const double arc = spacing+frame.angle-previous.angle;
            const Flow current{(now.mass-old.mass)/arc,(now.impulse-old.impulse)/arc};
            auto& prior = frame.rate[i];
            frame.meanRate[i] = { .5*(current.mass+prior.mass),.5*(current.impulse+prior.impulse) };
            prior = current;
        }
        if (frame.last.empty()) {
            std::size_t size = 0;
            for (const auto& duct : net.runners()) size += duct.size();
            frame.last.resize(size);
            frame.mean.resize(size);
        }
        std::size_t j = 0;
        for (const auto& duct : net.runners()) for (std::size_t k = 0; k < duct.size(); ++k,++j) {
            const auto& p = duct.cell(k).parcel;
            auto& average = frame.mean[j];
            average = {};
            average.add(frame.last[j],T(.5));
            average.add(p,T(.5));
            frame.last[j] = p;
        }
        ++count;
    }

    DuctPhase<T> at(double start, double angle, double speed) {
        if (!reduced) return {};
        Bin bin = index(angle);
        if (angle < bin*spacing+frames[slot(bin)].angle) --bin;
        const auto& a = frames[slot(bin)];
        const auto& b = frames[slot(bin+1)];
        const double t = std::clamp((angle-bin*spacing-a.angle)/(spacing+b.angle-a.angle),0.,1.);
        const double left = bin*spacing+a.angle;
        if (!(angle > start) || start < (bin-1)*spacing+frames[slot(bin-1)].angle) {
            invalidate(Rejection::interval);
            return {};
        }
        if (!close(speed,std::lerp(a.speed,b.speed,t),.02)) {
            invalidate(Rejection::speed);
            return {};
        }
        const double before = std::clamp(left-start,0.,angle-start);
        return {a.mean,b.mean,T(t),a.meanRate,b.meanRate,before,angle-start-before};
    }
};
}

} // namespace SimulatorSandbox
