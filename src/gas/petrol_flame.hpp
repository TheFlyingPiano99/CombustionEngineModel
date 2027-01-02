#pragma once
#include "gas/two_zone.hpp"
#include "editor/physical_input.hpp"
#include <numbers>
#include <vector>

namespace SimulatorSandbox {

namespace cycle {
template<class T>
struct FlameSpeed {
    T laminar_m_s{}, turbulent_m_s{}, eddy_m{};
    bool extrapolated{};

    // Metghalchi-Keck iso-octane fit. The velocity and length scales below
    // are construction estimates, not coefficients fitted to engine output.
    static FlameSpeed estimate(const typename TwoZone<T>::Zone& u, T pressure,
                               T residual, T meanPiston, T intakeJet, T gap, T bore) {
        if (!(pressure > 0 && residual >= 0 && residual <= 1 && meanPiston >= 0 &&
              intakeJet >= 0 && gap > 0 && bore > 0))
            throw std::invalid_argument("Invalid flame conditions");
        if (!u.kg[oxygen] || !u.kg[isoOctane]) return {};
        const T phi = u.kg[isoOctane]*oxygenRatio<T>(isoOctane)/u.kg[oxygen];
        const T atm = pressure/T(101325);
        const T delta = phi-T(1.13);
        const T reference = T(.2632)-T(.8472)*delta*delta;
        const T dilution = 1-T(2.1)*residual;
        FlameSpeed s;
        s.extrapolated = u.kelvin < 298 || u.kelvin > 750 || atm < T(.4) || atm > 40 ||
                         phi < T(.8) || phi > T(1.5) || residual > T(.2);
        if (reference <= 0 || dilution <= 0) return s;
        s.laminar_m_s = reference*dilution*std::pow(u.kelvin/T(298),T(2.18)-T(.8)*(phi-1))
                                        *std::pow(atm,T(-.16)+T(.22)*(phi-1));
        s.turbulent_m_s = std::hypot(meanPiston,T(.08)*intakeJet);
        s.eddy_m = std::min(T(.01)*bore,T(.1)*gap);
        return s;
    }
};

// The progress variable is the union of spherical fronts in charge
// coordinates. Evaluate the axial interval at equal-area disk samples.
// Overlap is resolved before taking a mass difference, including when
// the second magneto fires late. All scratch space is allocated at assembly.
template<class T>
class PetrolFlame {
public:
    struct Plug { T x, y, depth; };
    PetrolFlame(T bore, std::vector<Plug> plugs)
        : radius(bore/2), area(std::numbers::pi_v<T>*radius*radius),
          origins(std::move(plugs)), travel(origins.size(),-1),
          distance2(samples*origins.size()), intervals(origins.size()) {
        if (!(radius > 0) || origins.empty()) throw std::invalid_argument("Invalid ignition geometry");
        flush = true;
        for (const auto& p : origins) {
            if (!(std::hypot(p.x,p.y) < radius && p.depth >= 0))
                throw std::invalid_argument("Plug outside bore");
            if (p.depth) flush = false;
        }
        for (unsigned j = 0; j < samples; ++j) {
            const T r = radius*std::sqrt((T(j)+T(.5))/T(samples));
            const T angle = std::numbers::pi_v<T>*(3-std::sqrt(T(5)))*j;
            const T x = r*std::cos(angle), y = r*std::sin(angle);
            for (std::size_t i = 0; i < origins.size(); ++i) {
                const T dx = origins[i].x-x, dy = origins[i].y-y;
                distance2[j*origins.size()+i] = dx*dx+dy*dy;
            }
        }
    }

    static PetrolFlame assemble(const engine_document::ResolvedDrawing& resolved,
                                std::size_t cylinder, unsigned circuits) {
        using Q = engine_document::Quantity;
        std::vector<Plug> plugs;
        for (unsigned i = 0; i < circuits; ++i)
            plugs.push_back({T(resolved.value({Q::plugX,cylinder,i})),
                             T(resolved.value({Q::plugY,cylinder,i})),
                             T(resolved.value({Q::plugDepth,cylinder,i}))});
        return PetrolFlame(T(resolved.value({Q::bore})),std::move(plugs));
    }
    void spark(std::size_t circuit) {
        auto& r = travel.at(circuit);
        const auto& p = origins[circuit];
        for (std::size_t i = 0; i < travel.size(); ++i) if (travel[i] >= 0) {
            const auto& q = origins[i];
            if (p.x == q.x && p.y == q.y && p.depth == q.depth) return;
        }
        if (r < 0) r = 0;
    }
    void reset() {
        std::fill(travel.begin(),travel.end(),T(-1));
        reached = reacted = 0;
    }
    T entrainedFraction() const { return reached; }
    T reactedFraction() const { return reacted; }
    T farthest_m(std::size_t circuit, T gap) const {
        const auto& p = origins.at(circuit);
        return std::hypot(radius+std::hypot(p.x,p.y),std::max(p.depth,gap-p.depth));
    }
    // Return the fraction of the CURRENT unburned mixture to transfer.
    // Laminar sweep reacts directly. Entrained eddies burn with tau=l/S_L.
    T advance(T dt, T gap, const FlameSpeed<T>& speed) {
        if (!(dt >= 0 && gap > 0 && speed.laminar_m_s >= 0 &&
              speed.turbulent_m_s >= 0 && speed.eddy_m >= 0))
            throw std::invalid_argument("Invalid flame step");
        if (!dt || reacted == 1 || !speed.laminar_m_s) return 0;
        const T velocity = speed.laminar_m_s+speed.turbulent_m_s;
        const T distance = dt*velocity;
        bool active = false;
        for (auto& r : travel) if (r >= 0) {
            active = true;
            r += distance;
        }
        if (!active) return 0;
        // A retreating piston must not unburn charge or entrain it twice.
        const T next = reached == 1 ? T(1) : std::max(reached,coverage(gap));
        T pending = 0;
        if (speed.eddy_m && speed.turbulent_m_s) {
            const T x = dt*speed.laminar_m_s/speed.eddy_m;
            const T swept = (next-reached)*speed.turbulent_m_s/velocity;
            const T decay = -std::expm1(-x);
            // Exact lag for a constant entrainment rate during this step.
            pending = (reached-reacted)*(1-decay)+swept*(x > 0 ? decay/x : T(1));
        }
        reached = next;
        const T burned = std::clamp(next-pending,reacted,next);
        const T share = (burned-reacted)/(1-reacted);
        reacted = burned;
        return share;
    }

private:
    static constexpr unsigned samples = 512;
    T radius, area;
    std::vector<Plug> origins;
    std::vector<T> travel, distance2;
    std::vector<std::pair<T,T>> intervals;
    T reached{}, reacted{};
    bool flush;

    T coverage(T gap) {
        // Exact segment volume for a kernel still clear of the liner and
        // other kernels, including kernels smaller than the disk spacing.
        T volume = 0;
        bool isolated = true;
        for (std::size_t i = 0; i < travel.size(); ++i) if (travel[i] > 0) {
            const T r = travel[i];
            const auto& p = origins[i];
            if (r >= farthest_m(i,gap)) return 1;
            const bool central = !p.x && !p.y;
            if (!central && r+std::hypot(p.x,p.y) > radius) isolated = false;
            for (std::size_t j = 0; j < i; ++j) if (travel[j] > 0) {
                const auto& q = origins[j];
                if (std::hypot(p.x-q.x,p.y-q.y,p.depth-q.depth) < r+travel[j]) isolated = false;
            }
            const T clip = central && r > radius ? std::sqrt(r*r-radius*radius) : 0;
            const auto primitive = [&](T z) {
                z = std::clamp(z,-r,r);
                const T cut = std::clamp(z,-clip,clip);
                return z*(r*r-z*z/3)-cut*(clip*clip-cut*cut/3);
            };
            volume += std::numbers::pi_v<T>*(primitive(gap-p.depth)-primitive(-p.depth));
        }
        if (isolated) return std::clamp(volume/(area*gap),T(0),T(1));

        T length = 0;
        for (unsigned j = 0; j < samples; ++j) {
            const T* d = distance2.data()+j*travel.size();
            T tallest = 0;
            std::size_t count = 0;
            for (std::size_t i = 0; i < travel.size(); ++i) if (travel[i] > 0) {
                const T h2 = travel[i]*travel[i]-d[i];
                if (flush) tallest = std::max(tallest,h2);
                else if (h2 > 0) {
                    const T h = std::sqrt(h2);
                    intervals[count++] = {std::max(T(0),origins[i].depth-h),
                                          std::min(gap,origins[i].depth+h)};
                }
            }
            if (flush) length += std::min(gap,std::sqrt(tallest));
            else {
                std::sort(intervals.begin(),intervals.begin()+count);
                T end = 0;
                for (std::size_t k = 0; k < count; ++k) {
                    const auto [low,high] = intervals[k];
                    length += std::max(T(0),high-std::max(low,end));
                    end = std::max(end,high);
                }
            }
        }
        return std::clamp(length/(samples*gap),T(0),T(1));
    }
};
}

} // namespace SimulatorSandbox
