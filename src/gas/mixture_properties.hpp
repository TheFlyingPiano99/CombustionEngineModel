#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace SimulatorSandbox {

namespace cycle {
enum Species : unsigned { nitrogen, oxygen, carbonDioxide, steam, isoOctane, heptane,
                          liquidIsoOctane, liquidHeptane, speciesCount };
template<class T> using Masses = std::array<T, speciesCount>;

namespace detail {
// NASA7 cp/R coefficients from Cantera nasa_gas.yaml. See
// docs/engines/mixture-properties.md for the species and energy convention.
using Coefficients = std::array<double,5>;
struct SpeciesData {
    double kg_kmol;
    Coefficients low, high;
    double R = 8314.462618/kg_kmol;
};
inline constexpr SpeciesData species[] = {
    {28.0134, {3.53100528,-1.23660987e-4,-5.02999437e-7,2.43530612e-9,-1.40881235e-12},
              {2.95257626,1.39690057e-3,-4.92631691e-7,7.86010367e-11,-4.60755321e-15}},
    {31.998, {3.78245636,-2.99673415e-3,9.847302e-6,-9.68129508e-9,3.24372836e-12},
             {3.66096083,6.56365523e-4,-1.41149485e-7,2.05797658e-11,-1.29913248e-15}},
    {44.0094, {2.35677352,8.98459677e-3,-7.12356269e-6,2.45919022e-9,-1.43699548e-13},
              {4.63659493,2.74131991e-3,-9.95828531e-7,1.60373011e-10,-9.16103468e-15}},
    {18.01528, {4.19864056,-2.0364341e-3,6.52040211e-6,-5.48797062e-9,1.77197817e-12},
               {2.67703787,2.97318329e-3,-7.7376969e-7,9.44336689e-11,-4.26900959e-15}},
    {114.2285, {.815737338,.0732643959,1.78300688e-5,-6.9358962e-8,3.21629382e-11},
               {15.9899273,.055318479,-1.95267072e-5,3.11779172e-9,-1.85312577e-13}},
    {100.2019, {11.1532484,-9.49415433e-3,1.95571181e-4,-2.4975252e-7,9.84873213e-11},
               {18.5354704,.0391420468,-1.38030268e-5,2.22403874e-9,-1.3345258e-13}}
};
// The scalar and batched inversions share the same polynomial and order
// of operations. The latter evaluates four different compositions.
template<class V>
inline V integral(const std::array<V,5>& c, V t) {
    return t*(c[0]+t*(c[1]*V(.5)+t*(c[2]/3+t*(c[3]*V(.25)+t*c[4]/5))));
}
template<class V>
inline V heatCapacity(const std::array<V,5>& c,V t) {
    return c[0]+t*(c[1]+t*(c[2]+t*(c[3]+t*c[4])));
}
}

// A common-temperature mixture, including any entrained liquid. Combine
// polynomial coefficients once per composition change, outside inversion.
template<class T>
class Mixture {
    using Polynomial = std::array<T,5>;
    Polynomial low{}, high{};
    T gasConstant{}, h0{}, hSwitch{};
    T dryOxygenFraction{};
    bool dryAir{};
public:
    static constexpr T reference = T(298.15), split = T(1000);
private:

    static T integral(const Polynomial& c, T t) {
        return detail::integral(c,t);
    }
    static T heatCapacity(const Polynomial& c,T t) {
        return detail::heatCapacity(c,t);
    }
    // NIST Shomate fits below the NASA7 interval, dry N2/O2 only.
    // Use differences from 200 K so h and entropy retain their references.
    enum class Property { cp, enthalpy, entropy };
    template<Property which>
    T cold(T kelvin) const {
        const double t = double(kelvin)*.001, base = .2;
        const auto evaluate = [=](double a, double b, double c, double d, double e) {
            if constexpr (which == Property::cp) return a+t*(b+t*(c+t*d))+e/(t*t);
            const auto primitive = [=](double x) {
                if constexpr (which == Property::enthalpy)
                    return 1000*(x*(a+x*(b/2+x*(c/3+x*d/4)))-e/x);
                else return a*std::log(x)+x*(b+x*(c/2+x*d/3))-e/(2*x*x);
            };
            return primitive(t)-primitive(base);
        };
        const double n = evaluate(28.98641,1.853978,-9.647459,16.63537,.000117)/.0280134;
        const double o = evaluate(31.32234,-20.23531,57.86644,-36.50624,-.007374)/.031998;
        return T(std::lerp(n,o,double(dryOxygenFraction)));
    }
    void check(T t) const {
        if (!(t >= lowerLimit() && t <= maximum)) throw std::out_of_range("Mixture outside supported temperature range");
    }
public:
    static constexpr T minimum = T(200), maximum = T(6000);
    T lowerLimit() const { return dryAir ? T(100) : minimum; }
private:
    template<bool lowOnly>
    explicit Mixture(const Masses<T>& mass, std::bool_constant<lowOnly>) {
        T sum{};
        for (auto m : mass) {
            if (!(m >= 0)) throw std::invalid_argument("Invalid species mass");
            sum += m;
        }
        if (!(sum > 0 && std::isfinite(sum))) throw std::invalid_argument("No finite mixture mass");
        if constexpr (!lowOnly) {
            dryAir = std::all_of(mass.begin()+carbonDioxide,mass.end(),[](T m) { return m == 0; });
            if (dryAir) dryOxygenFraction = mass[oxygen]/sum;
        }
        for (unsigned i = 0; i < liquidIsoOctane; ++i) {
            if (mass[i] == 0) continue;
            const auto& data = detail::species[i];
            const T weight = mass[i]/sum*T(data.R);
            gasConstant += weight;
            for (unsigned j = 0; j < low.size(); ++j) {
                low[j] += weight*T(data.low[j]);
                if constexpr (!lowOnly) high[j] += weight*T(data.high[j]);
            }
        }
        const T liquid = mass[liquidIsoOctane]*2120 + mass[liquidHeptane]*2240;
        const T liquidCp = liquid == 0 ? T(0) : liquid/sum;
        low[0] += liquidCp;
        const T vapor = mass[isoOctane]*307000 + mass[heptane]*365000;
        const T vaporization = vapor == 0 ? T(0) : vapor/sum;
        h0 = vaporization - integral(low, reference);
        if constexpr (!lowOnly) {
            high[0] += liquidCp;
            hSwitch = h0 + integral(low, split) - integral(high, split);
        }
    }
public:
    explicit Mixture(const Masses<T>& mass) : Mixture(mass,std::false_type{}) {}
    T R() const { return gasConstant; } // J/(kg K)
    T cp(T t) const {
        check(t);
        if (t < minimum) return cold<Property::cp>(t);
        return heatCapacity(t < split ? low : high,t);
    }
    T cv(T t) const { return cp(t)-R(); }
    T h(T t) const {
        check(t);
        if (t < minimum) return h0 + integral(low,minimum) + cold<Property::enthalpy>(t);
        return t < split ? h0 + integral(low,t) : hSwitch + integral(high,t);
    }
    T u(T t) const { return h(t)-R()*t; } // J/kg
    // At fixed composition ds = cv dT/T + R d(log V).
    T thermalEntropyChange(T a, T b) const {
        check(a);
        check(b);
        const auto part = [&](const Polynomial& c, T x, T y) {
            const auto polynomial = [&](T t) {
                return t*(c[1]+t*(c[2]/2+t*(c[3]/3+t*c[4]/4)));
            };
            return (c[0]-R())*std::log(y/x) + (polynomial(y)-polynomial(x));
        };
        if (a > b) return -thermalEntropyChange(b,a);
        if (a < minimum) {
            const T end = std::min(b,minimum);
            const T change = cold<Property::entropy>(end)-cold<Property::entropy>(a)-R()*std::log(end/a);
            return b > minimum ? change+thermalEntropyChange(minimum,b) : change;
        }
        if (b <= split) return part(low,a,b);
        if (a >= split) return part(high,a,b);
        return part(low,a,split) + part(high,split,b);
    }
    struct ThermalState { T kelvin, cp, gasConstant; };
    // Transport usually leaves a cell in the same polynomial interval.
    // Try the same Newton steps without building the unused hot branch.
    // Restart the fully bracketed solve on any excursion or near a bound.
    static ThermalState recover(const Masses<T>& mass, T energy, T guess) {
        if (guess > minimum && guess < split) {
            const Mixture mix(mass,std::true_type{});
            T t = guess, lo = minimum, hi = split;
            for (int i = 0; i < 6; ++i) {
                const T residual = mix.h0+integral(mix.low,t)-mix.R()*t-energy;
                const T cp = heatCapacity(mix.low,t);
                const T delta = residual/(cp-mix.R());
                if (std::abs(delta) <= T(8)*std::numeric_limits<T>::epsilon()*t) {
                    if (t > minimum+1 && t < split-1) return {t,cp,mix.R()};
                    break;
                }
                if (residual < 0) lo = t;
                else hi = t;
                t -= delta;
                if (!(t > lo && t < hi)) break;
            }
        }
        const Mixture mix(mass);
        const T t = mix.temperature(energy,guess);
        return {t,mix.cp(t),mix.R()};
    }
    T temperature(T energy_J_kg, T guess = reference) const {
        T lo = minimum, hi = maximum;
        if (dryAir && energy_J_kg < u(minimum)) lo = lowerLimit();
        if (!(energy_J_kg >= u(lo) && energy_J_kg <= u(hi)))
            throw std::out_of_range("Mixture energy outside supported range");
        T t = std::isfinite(guess) ? std::clamp(guess,lo,hi) : reference;
        for (int i = 0; i < 64; ++i) {
            const T residual = u(t)-energy_J_kg;
            const T delta = residual/cv(t);
            if (std::abs(delta) <= T(8)*std::numeric_limits<T>::epsilon()*t) return t;
            if (residual < 0) lo = t;
            else hi = t;
            const T next = t-delta;
            t = next > lo && next < hi ? next : (lo+hi)/2;
        }
        throw std::runtime_error("Mixture inversion did not converge");
    }
};
}

} // namespace SimulatorSandbox
