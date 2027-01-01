#pragma once
#include "gas/cycle_charge.hpp"

namespace SimulatorSandbox {

namespace cycle {
// Premixed spark-ignition charge. A missing zone has exactly zero inventory,
// including at the first spark and when the flame reaches the last parcel.
template<class T>
class TwoZone {
public:
    struct Zone {
        Masses<T> kg{};
        T energy_J{}, volume_m3{}, kelvin{};
        T mass() const { return std::accumulate(kg.begin(),kg.end(),T{}); }
    };
    struct Step { T work_J{}, fuel_kg{}; };

    explicit TwoZone(const Charge<T>& charge)
        : cold{charge.species_kg(),charge.energy_J(),charge.volume_m3(),charge.temperature_K()},
          pressure(charge.pressure_Pa()) {
        if (!(pressure > 0)) throw std::invalid_argument("No gas in chamber");
    }
    const Zone& unburned() const { return cold; }
    const Zone& burned() const { return hot; }
    T pressure_Pa() const { return pressure; }
    T volume_m3() const { return cold.volume_m3+hot.volume_m3; }
    T energy_J() const { return cold.energy_J+hot.energy_J; }
    Masses<T> species_kg() const {
        auto m = cold.kg;
        for (unsigned i = 0; i < speciesCount; ++i) m[i] += hot.kg[i];
        return m;
    }

    // Input is the mass of mixture traversed by the flame, including inert
    // diluent. Move it with its own energy and volume before exchanging work.
    Step advance(T volume, T swept_kg, T coldHeat_J = 0, T hotHeat_J = 0,
                 double change = std::numeric_limits<double>::quiet_NaN()) {
        if (!(volume > 0 && swept_kg >= 0 && std::isfinite(volume+swept_kg)))
            throw std::invalid_argument("Invalid chamber step");
        Zone u = cold, b = hot;
        if ((!u.volume_m3 && coldHeat_J) || (!b.volume_m3 && hotHeat_J))
            throw std::invalid_argument("Heat assigned to an empty zone");
        u.energy_J += coldHeat_J;
        b.energy_J += hotHeat_J;
        Step result;
        if (swept_kg && u.kg[isoOctane] && u.kg[oxygen]) {
            const T f = std::min(T(1),swept_kg/u.mass());
            Masses<T> parcel;
            for (unsigned i = 0; i < speciesCount; ++i) {
                parcel[i] = f*u.kg[i];
                u.kg[i] -= parcel[i];
            }
            result.fuel_kg = oxidize(parcel,isoOctane,parcel[isoOctane]);
            for (unsigned i = 0; i < speciesCount; ++i) b.kg[i] += parcel[i];
            b.energy_J += f*u.energy_J + result.fuel_kg*heatingValue<T>(isoOctane);
            b.volume_m3 += f*u.volume_m3;
            if (!b.kelvin) b.kelvin = u.kelvin;
            if (f == 1) u = {};
            else {
                u.energy_J *= 1-f;
                u.volume_m3 *= 1-f;
            }
        }
        const T initial = volume_m3();
        if (volume == initial && !result.fuel_kg && !coldHeat_J && !hotHeat_J &&
            !(std::isfinite(change) && change)) return result;
        T p;
        if (u.volume_m3 && b.volume_m3) {
            p = equilibrate(u,b,volume);
            result.work_J = (pressure+p)/2*(volume-initial);
        } else {
            auto& only = u.volume_m3 ? u : b;
            const Mixture<T> mix(only.kg);
            const T mass = only.mass();
            only.kelvin = mix.temperature(only.energy_J/mass,only.kelvin);
            if (std::is_same_v<T,float> && std::abs(change) < .001*initial) {
                const double gamma = mix.cp(only.kelvin)/mix.cv(only.kelvin);
                result.work_J = T(smallVolumeWork(mass*mix.R()*only.kelvin/initial,gamma,initial,change));
                only.energy_J -= result.work_J;
                only.kelvin = mix.temperature(only.energy_J/mass,only.kelvin);
                only.volume_m3 = volume;
            } else if (volume != initial) {
                Charge<T> charge(only.kg,initial,only.kelvin);
                charge.displace(volume);
                result.work_J = only.energy_J-charge.energy_J();
                only = {only.kg,charge.energy_J(),volume,charge.temperature_K()};
            }
            p = mass*mix.R()*only.kelvin/volume;
        }
        cold = u;
        hot = b;
        pressure = p;
        return result;
    }

private:
    Zone cold, hot;
    T pressure;

    // Solve both first laws U-U* + p_mean (V-V*) = 0 together. Eliminate
    // p = sum(mRT)/V and use the analytic 2x2 Jacobian. Per-mass residuals
    // avoid subtracting the entire cylinder inventory to resolve a tiny kernel.
    T equilibrate(Zone& u, Zone& b, T volume) const {
        const Mixture<T> a(u.kg), z(b.kg);
        const T mu = u.mass(), mb = b.mass();
        const T pu = mu*a.R()/volume, pb = mb*z.R()/volume;
        for (int i = 0; i < 32; ++i) {
            const T p = pu*u.kelvin + pb*b.kelvin;
            const T mean = (pressure+p)/2;
            const T vu = a.R()*u.kelvin/p, vb = z.R()*b.kelvin/p;
            const T du = vu-u.volume_m3/mu, db = vb-b.volume_m3/mb;
            const T ru = a.u(u.kelvin)-u.energy_J/mu+mean*du;
            const T rb = z.u(b.kelvin)-b.energy_J/mb+mean*db;
            const T xu = du/2-mean*vu/p, xb = db/2-mean*vb/p;
            const T aa = a.cv(u.kelvin)+mean*a.R()/p+xu*pu, ab = xu*pb;
            const T ba = xb*pu, bb = z.cv(b.kelvin)+mean*z.R()/p+xb*pb;
            const T det = aa*bb-ab*ba;
            const T tu = (bb*ru-ab*rb)/det, tb = (aa*rb-ba*ru)/det;
            constexpr T eps = 8*std::numeric_limits<T>::epsilon();
            if (std::abs(tu) <= eps*u.kelvin && std::abs(tb) <= eps*b.kelvin) {
                u.volume_m3 = mu*vu;
                b.volume_m3 = mb*vb;
                u.energy_J -= mean*du*mu;
                b.energy_J -= mean*db*mb;
                return p;
            }
            u.kelvin = std::clamp(u.kelvin-tu,a.minimum,a.maximum);
            b.kelvin = std::clamp(b.kelvin-tb,z.minimum,z.maximum);
        }
        throw std::out_of_range("Two-zone state outside converged property range");
    }
};
}

} // namespace SimulatorSandbox
