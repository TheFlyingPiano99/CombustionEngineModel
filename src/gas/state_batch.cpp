#include "gas/duct.hpp"
#include <immintrin.h>

namespace SimulatorSandbox {

namespace cycle::detail {
namespace {
struct Four {
    __m256d v;
    Four() = default;
    Four(__m256d x) : v(x) {}
    Four(double x) : v(_mm256_set1_pd(x)) {}
    friend Four operator+(Four a,Four b) { return _mm256_add_pd(a.v,b.v); }
    friend Four operator-(Four a,Four b) { return _mm256_sub_pd(a.v,b.v); }
    friend Four operator*(Four a,Four b) { return _mm256_mul_pd(a.v,b.v); }
    friend Four operator/(Four a,Four b) { return _mm256_div_pd(a.v,b.v); }
    friend Four operator<(Four a,Four b) { return _mm256_cmp_pd(a.v,b.v,_CMP_LT_OQ); }
    friend Four operator&(Four a,Four b) { return _mm256_and_pd(a.v,b.v); }
    friend Four operator|(Four a,Four b) { return _mm256_or_pd(a.v,b.v); }
    bool all() const { return _mm256_movemask_pd(v) == 15; }
    bool any() const { return _mm256_movemask_pd(v) != 0; }
    Four nonnegative() const { return _mm256_cmp_pd(v,_mm256_setzero_pd(),_CMP_GE_OQ); }
    Four within(Four tol) const {
        return _mm256_cmp_pd(_mm256_andnot_pd(_mm256_set1_pd(-0.),v),tol.v,_CMP_LE_OQ);
    }
    Four root() const { return _mm256_sqrt_pd(v); }
    void store(double* out) const { _mm256_store_pd(out,v); }
    Four choose(Four yes,Four no) const { return _mm256_blendv_pd(no.v,yes.v,v); }
};

struct Eight {
    __m256 v;
    Eight() = default;
    Eight(__m256 x) : v(x) {}
    Eight(float x) : v(_mm256_set1_ps(x)) {}
    friend Eight operator+(Eight a,Eight b) { return _mm256_add_ps(a.v,b.v); }
    friend Eight operator-(Eight a,Eight b) { return _mm256_sub_ps(a.v,b.v); }
    friend Eight operator*(Eight a,Eight b) { return _mm256_mul_ps(a.v,b.v); }
    friend Eight operator/(Eight a,Eight b) { return _mm256_div_ps(a.v,b.v); }
    friend Eight operator<(Eight a,Eight b) { return _mm256_cmp_ps(a.v,b.v,_CMP_LT_OQ); }
    friend Eight operator&(Eight a,Eight b) { return _mm256_and_ps(a.v,b.v); }
    friend Eight operator|(Eight a,Eight b) { return _mm256_or_ps(a.v,b.v); }
    bool all() const { return _mm256_movemask_ps(v) == 255; }
    bool any() const { return _mm256_movemask_ps(v) != 0; }
    Eight nonnegative() const { return _mm256_cmp_ps(v,_mm256_setzero_ps(),_CMP_GE_OQ); }
    Eight within(Eight tol) const {
        return _mm256_cmp_ps(_mm256_andnot_ps(_mm256_set1_ps(-0.f),v),tol.v,_CMP_LE_OQ);
    }
    Eight root() const { return _mm256_sqrt_ps(v); }
    void store(float* out) const { _mm256_store_ps(out,v); }
    Eight choose(Eight yes,Eight no) const { return _mm256_blendv_ps(no.v,yes.v,v); }
};

// A group commits only after every lane passes. A branch crossing, invalid
// inventory or a failed Newton step replays the original cells individually.
template<bool hot,class T>
bool invert(GasCell<T>* const* p) {
    using Cell = GasCell<T>;
    using M = Mixture<T>;
    using Pack = std::conditional_t<std::is_same_v<T,double>,Four,Eight>;
    constexpr int width = 32/sizeof(T);
    const auto gather = [&](auto field) -> Pack {
        if constexpr (width == 4)
            return _mm256_setr_pd(field(*p[0]),field(*p[1]),field(*p[2]),field(*p[3]));
        else
            return _mm256_setr_ps(field(*p[0]),field(*p[1]),field(*p[2]),field(*p[3]),
                                  field(*p[4]),field(*p[5]),field(*p[6]),field(*p[7]));
    };
    std::array<Pack,speciesCount> kg;
    Pack mass(0.), valid = Pack(0.) < 1.;
    for (unsigned i=0; i<speciesCount; ++i) {
        kg[i] = gather([i](const Cell& c) { return c.parcel.kg[i]; });
        valid = valid & kg[i].nonnegative();
        mass = mass+kg[i];
    }
    if (!(valid & (0. < mass) & (mass < std::numeric_limits<T>::infinity())).all()) return false;
    const Pack volume = gather([](const Cell& c) { return c.volume; });
    const Pack speed = gather([](const Cell& c) { return c.parcel.momentum_Ns; })/mass;
    const Pack energy = gather([](const Cell& c) { return c.parcel.energy_J; })/mass-.5*speed*speed;
    Pack t = gather([](const Cell& c) { return c.gas.kelvin; });
    Pack r(0.);
    std::array<Pack,5> low{}, high{};
    for (unsigned i=0; i<liquidIsoOctane; ++i) {
        if (!(0. < kg[i]).any()) continue;
        const auto& data = species[i];
        const Pack weight = kg[i]/mass*T(data.R);
        r = r+weight;
        for (unsigned j=0; j<5; ++j) {
            low[j] = low[j]+weight*T(data.low[j]);
            if constexpr (hot) high[j] = high[j]+weight*T(data.high[j]);
        }
    }
    const Pack liquid = (kg[liquidIsoOctane]*2120+kg[liquidHeptane]*2240)/mass;
    low[0] = low[0]+liquid;
    Pack base = (kg[isoOctane]*307000+kg[heptane]*365000)/mass-integral(low,Pack(M::reference));
    if constexpr (hot) {
        high[0] = high[0]+liquid;
        base = base+integral(low,Pack(M::split))-integral(high,Pack(M::split));
    }
    const auto& poly = hot ? high : low;
    constexpr T lower = hot ? M::split : M::minimum, upper = hot ? M::maximum : M::split;
    Pack lo(lower), hi(upper);
    for (int i=0; i<6; ++i) {
        const Pack residual = base+integral(poly,t)-r*t-energy;
        const Pack cp = heatCapacity(poly,t);
        const Pack delta = residual/(cp-r);
        const Pack tolerance = (8*std::numeric_limits<T>::epsilon())*t;
        const Pack done = delta.within(tolerance);
        if (done.all()) {
            const Pack rt = r*t, gamma = cp/(cp-r), density = mass/volume;
            if (!((lower+1 < t) & (t < upper-1) & (0. < rt) & (0. < volume)).all()) return false;
            alignas(32) T out[6][width];
            density.store(out[0]);
            speed.store(out[1]);
            (density*rt).store(out[2]);
            t.store(out[3]);
            (gamma*rt).root().store(out[4]);
            gamma.store(out[5]);
            for (int j=0; j<width; ++j)
                p[j]->gas = {out[0][j],out[1][j],out[2][j],out[3][j],out[4][j],out[5][j]};
            return true;
        }
        const Pack below = residual < 0.;
        lo = below.choose(t,lo);
        hi = below.choose(hi,t);
        // Freeze converged lanes at the first acceptable iterate.
        t = done.choose(t,t-delta);
        if (!(done | ((lo < t) & (t < hi))).all()) return false;
    }
    return false;
}
}

bool recoverBatch(GasCell<double>* const* group,bool hot) {
    return hot ? invert<true>(group) : invert<false>(group);
}
bool recoverBatch(GasCell<float>* const* group,bool hot) {
    return hot ? invert<true>(group) : invert<false>(group);
}
}

} // namespace SimulatorSandbox
