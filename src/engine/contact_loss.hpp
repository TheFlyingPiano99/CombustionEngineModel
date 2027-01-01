#pragma once
#include "editor/engine_document.hpp"

namespace SimulatorSandbox {

namespace cycle {
// The lubricant film is common to parallel feeds. Their shares cancel
// between gallery flow, oil demand and film volume (lubrication.hpp).
template<class T>
class ContactLoss {
    using Journal = JournalBearingParameters<T>;
    OilSystemParameters<T> p;
    Journal main, rod;
    double bore, circumference, film, viscosity, availability, pickup, intact;
    T lastTemperature{};
    bool sump, premix;
    double boundary(double wet) const {
        return std::lerp(double(p.boundary.dry),double(p.boundary.oiled),wet);
    }
    static double blend(double speed, double scale) {
        return speed/std::sqrt(speed*speed+scale*scale);
    }
    double journal(const Journal& b, double force, double speed) const {
        const double r = b.radius_m, gap = b.clearance_m;
        const double shear = 2*std::numbers::pi*viscosity*speed*r*r*r*b.length_m/gap;
        const double load = force/b.count;
        const double duty = (r/gap)*(r/gap)*viscosity*speed*r*b.length_m
                            /(std::numbers::pi*std::max(load,1.));
        return b.count*shear*availability + force*r*boundary(availability)*blend(speed,.5)*
               std::exp(-duty*availability/b.transition);
    }
public:
    explicit ContactLoss(const engine_document::BasicDocument<T>& d,double oilFill = 1)
        : p(d.oil.value_or(OilSystemParameters<T>{})), bore(d.design.bore_m),
          circumference(std::numbers::pi*bore), film(d.oil ? p.residualFilm : 1),
          pickup(std::min(1.,oilFill/.30)), sump(bool(d.oil)), premix(!sump && d.scavenging.has_value()) {
        const auto inputs = d.resolve(d.design);
        using Q = engine_document::Quantity;
        const auto dimension = [&](Q key,T fallback) {
            const auto& field = inputs.at({key});
            return field.dependencies.empty() ? T(field.input.value) : fallback;
        };
        const T r = T(inputs.value({Q::journalRadius}));
        const T gap = T(inputs.value({Q::bearingClearance}));
        const auto bearing = [&](const std::optional<Journal>& drawing,T count) {
            const T length = premix ? T(inputs.value({Q::journalLength})) : r;
            auto b = drawing.value_or(Journal{r,length,gap,count});
            b.radius_m = dimension(Q::journalRadius,b.radius_m);
            b.clearance_m = dimension(Q::bearingClearance,b.clearance_m);
            if (!(b.clearance_m > 0 && b.clearance_m < b.radius_m && b.count > 0 &&
                  b.length_m > 0 && b.transition > 0))
                throw std::invalid_argument("Invalid journal dimensions");
            return b;
        };
        main = bearing(p.mainBearings,T(d.layout.cylinders.size()+1));
        rod = bearing(p.rodBearing,1);
        auto& q = p.piston;
        if (!sump) {
            const T scale = T(bore/.1);
            q.ringTension_N *= scale;
            q.skirtArea_m2 *= scale*scale;
            q.coldClearance_m *= scale;
            q.ringHeight_m = T(inputs.value({Q::ringWidth}));
        }
        q.ringHeight_m = dimension(Q::ringWidth,q.ringHeight_m);
        if (premix) {
            const double rho = inputs.value({Q::oilDensity});
            p.oil.density_kg_m3 = T(rho);
            p.oil.viscosity40C_Pas = T(rho*inputs.value({Q::oilViscosity40}));
            p.oil.viscosity100C_Pas = T(rho*inputs.value({Q::oilViscosity100}));
            p.oil.vogelTemperature_K = T(inputs.value({Q::oilVogelTemperature}));
            p.oil.specificHeat_J_kgK = T(inputs.value({Q::oilSpecificHeat}));
            p.initialTemperature_K = T(inputs.value({Q::journalStart}));
        }
        p.oil.validate();
        setTemperature(p.initialTemperature_K);
    }
    void setTemperature(T temperature) {
        if (temperature != lastTemperature) {
            viscosity = p.oil.viscosity_Pas(temperature);
            intact = 1-p.oil.degradation(temperature);
            lastTemperature = temperature;
        }
        availability = film*intact;
    }
    double viscosity_Pas() const { return viscosity; }
    bool circulating() const { return sump && pickup > 0; }
    double linerShare() const { return circulating() ? p.piston.linerHeatShare : 1.; }
    double mainTorque(double load,double speed) const { return journal(main,load,speed); }
    double rodTorque(double load,double speed) const { return journal(rod,load,speed); }
    double radialClearance_m(T liner) const {
        const auto& q = p.piston;
        // coldClearance_m is radial. Expand each radius about the
        // common reference temperature before taking the difference.
        const double radius = bore/2;
        const double piston = radius-q.coldClearance_m;
        return q.coldClearance_m + radius*q.linerExpansion_per_K*(liner-293.15)
            - piston*q.pistonExpansion_per_K*(liner+q.pistonTemperatureRise_K-293.15);
    }
    double pistonForce(double pressure, double speed, T liner) const {
        const auto& q = p.piston;
        const double wet = film*(1-p.oil.degradation(liner));
        const double eta = p.oil.viscosity_Pas(liner);
        const double load = q.ringTension_N+std::max(0.,pressure)*circumference*q.ringHeight_m;
        const double duty = eta*speed*circumference*q.ringCount/std::max(load,1.);
        const double mu = boundary(wet)*std::exp(-duty*wet/q.ringTransition)
                          +q.ringHydrodynamic*std::sqrt(duty*wet);
        const double gap = radialClearance_m(liner);
        const double contact = q.skirtStiffness_N_m*std::max(0.,q.contactClearance_m-gap);
        const double shear = eta*speed*q.skirtArea_m2*wet/std::max(gap,double(q.contactClearance_m));
        return (mu*load+boundary(wet)*contact+shear)*blend(speed,.02);
    }
    double galleryPressure_Pa(double speed) const {
        return sump ? std::min(p.pumpDisplacement_m3_per_rad*speed*viscosity/p.galleryConductance_m3,
                               double(p.reliefPressure_kPa)*1000*pickup) : 0.;
    }
    void advance(double dt,double speed,T temperature) {
        if (!sump) {
            if (premix) setTemperature(temperature);
            return;
        }
        const double fill = galleryPressure_Pa(speed)*p.galleryConductance_m3/
                            (viscosity*p.pumpDisplacement_m3_per_rad*p.filmBuildUp_rad);
        const double use = speed/(p.supplyMargin*p.filmBuildUp_rad), drain = 1./p.drainTime_s;
        const double rate = fill+use+drain;
        film += ((fill+drain*p.residualFilm)/rate-film)*(-std::expm1(-rate*dt));
        setTemperature(temperature);
    }
};
}

} // namespace SimulatorSandbox
