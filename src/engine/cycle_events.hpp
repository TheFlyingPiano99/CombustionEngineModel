#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace SimulatorSandbox {

namespace cycle {
enum class Boundary { valveOpen, valveClose, sparkBegin, sparkEnd, injectionBegin, injectionEnd };
struct Event {
    Boundary kind;
    std::size_t component, circuit;
    double phase_rad, period_rad;
};

// Phase is unwrapped and owned by the caller. A segment spans one monotone
// crank trajectory, with speed varying linearly between its endpoints.
class EventSchedule {
    std::vector<Event> events;
    void window(Boundary begin, Boundary end, std::size_t id, std::size_t slot,
                double phase, double duration, double period) {
        if (!(period > 0 && duration > 0 && duration <= period && std::isfinite(period+phase)))
            throw std::invalid_argument("Invalid crank event window");
        events.push_back({begin,id,slot,phase,period});
        events.push_back({end,id,slot,phase+duration,period});
    }

public:
    template<class Drawing>
    explicit EventSchedule(const Drawing& d) {
        using enum Boundary;
        for (std::size_t i = 0; i < d.cams.size(); ++i) {
            const auto& cam = d.cams[i];
            window(valveOpen,valveClose,i,0,double(cam.opening_rad)-cam.offset_rad,cam.duration_rad,
                   2*std::numbers::pi/cam.ratio);
        }
        const auto& ignition = d.ignition;
        for (const auto& c : d.layout.cylinders) {
            if (d.diesel)
                window(injectionBegin,injectionEnd,c.number,0,-double(c.crankOffset_rad)-d.diesel->advance_rad,
                       d.diesel->duration_rad,4*std::numbers::pi);
            for (unsigned j = 0; j < ignition.magnetos; ++j) {
                const double base = ignition.distributors.empty() ? ignition.advance_rad :
                    ignition.distributors.at(j).advanceRadians(d.design.stroke_m,d.design.rodRatio);
                window(sparkBegin,sparkEnd,c.number,j,-double(c.crankOffset_rad)-base,
                       ignition.duration_rad,ignition.cycle_rad);
            }
        }
    }

    // Integrate over (start, end], notifying all coincident events in drawing
    // order after the interval ending at their common phase. A stationary
    // crank still advances the thermal clock. Reverse crossings carry sign -1.
    template<class Step, class Notify>
    double advance(double start, double dt, double w0, double w1, double sparkAdvance,
                   Step&& step, Notify&& notify) const {
        if (!(dt >= 0 && std::isfinite(start+dt+w0+w1+sparkAdvance)) || w0*w1 < 0)
            throw std::invalid_argument("Split crank motion at reversal");
        if (dt == 0) return start;
        const double finish = start + .5*(w0+w1)*dt;
        if (!std::isfinite(finish)) throw std::invalid_argument("Invalid crank travel");
        const int sign = finish >= start ? 1 : -1;
        const double eps = 32*std::numeric_limits<double>::epsilon()*
                           std::max({1.,std::abs(start),std::abs(finish)});
        const auto base = [&](const Event& e) {
            return e.phase_rad - ((e.kind == Boundary::sparkBegin || e.kind == Boundary::sparkEnd)
                                  ? sparkAdvance : 0.);
        };
        double angle = start, elapsed = 0;
        while (sign*(finish-angle) > eps) {
            double next = finish;
            bool hit = false;
            for (const auto& e : events) {
                const double origin = base(e);
                const double lap = std::floor((sign*(angle-origin)+eps)/e.period_rad) + 1;
                const double boundary = origin + sign*lap*e.period_rad;
                if (sign*(boundary-finish) > eps || sign*(boundary-angle) <= eps) continue;
                if (sign*(boundary-next) < -eps) next = boundary;
                hit = true;
            }
            double end = dt;
            if (next != finish) {
                const double fraction = (next-start)/(finish-start);
                const double speed = std::sqrt(std::lerp(w0*w0,w1*w1,fraction));
                end = 2*std::abs(next-start)/(std::abs(w0)+speed);
            }
            if (end > elapsed) step(end-elapsed,angle,next);
            if (hit) for (const auto& e : events)
                if (std::abs(std::remainder(next-base(e),e.period_rad)) <= eps) notify(e,sign);
            angle = next;
            elapsed = end;
        }
        if (elapsed < dt) step(dt-elapsed,angle,finish);
        return finish;
    }
};
}

} // namespace SimulatorSandbox
