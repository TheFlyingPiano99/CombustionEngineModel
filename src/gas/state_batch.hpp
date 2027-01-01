#pragma once
#include "gas/mixture_properties.hpp"
#if defined(CYCLE_AVX_RECOVERY) && defined(_MSC_VER)
#include <intrin.h>
#endif

namespace SimulatorSandbox {

namespace cycle {
template<class T> struct GasCell;

namespace detail {
#ifdef CYCLE_AVX_RECOVERY
bool recoverBatch(GasCell<double>* const* group,bool hot);
bool recoverBatch(GasCell<float>* const* group,bool hot);

inline bool canBatch() {
#ifdef _MSC_VER
    static const bool available = [] {
        int regs[4];
        __cpuid(regs,1);
        constexpr int avxAndOsXSAVE = (1<<28) | (1<<27);
        return (regs[2]&avxAndOsXSAVE) == avxAndOsXSAVE && (_xgetbv(0)&6) == 6;
    }();
    return available;
#else
    return __builtin_cpu_supports("avx");
#endif
}
#else
inline bool canBatch() { return false; }
#endif

// Two queues keep intake and exhaust polynomial intervals independent.
// No pointers survive a phase barrier, including the final partial group.
template<class T>
class StateBatch {
    using Cell = GasCell<T>;
    static constexpr unsigned width = 32/sizeof(T);
    Cell* pending[2][width];
    unsigned count[2]{};
    bool enabled;
    static void scalar(Cell& c) {
        c.gas = decltype(c.gas)::read(c.parcel,c.volume,c.gas.kelvin);
    }
public:
    explicit StateBatch(bool useBatch = true) : enabled(useBatch && canBatch()) {}
    void add(Cell& c) {
#ifdef CYCLE_AVX_RECOVERY
        if constexpr (std::is_same_v<T,double> || std::is_same_v<T,float>) {
            const T t = c.gas.kelvin;
            if (enabled && t > Mixture<T>::minimum && t < Mixture<T>::maximum) {
                const bool hot = t >= Mixture<T>::split;
                auto& group = pending[hot];
                auto& size = count[hot];
                group[size++] = &c;
                if (size == width) {
                    size = 0;
                    if (!recoverBatch(group,hot))
                        for (auto cell : group) scalar(*cell);
                }
                return;
            }
        }
#endif
        scalar(c);
    }
    void finish() {
        for (int i=0; i<2; ++i) {
#ifdef CYCLE_AVX_RECOVERY
            // A partial float packet often contains most of a runner
            // bank. Pad with an existing lane. Recovery gathers before
            // scattering, so duplicate lanes commit the same state and
            // failure still falls back once per distinct cell.
            if constexpr (std::is_same_v<T,float>) {
                if (count[i]>=3) {
                    for (unsigned j=count[i]; j<width; ++j) pending[i][j]=pending[i][0];
                    if (recoverBatch(pending[i],i!=0)) count[i]=0;
                }
            }
#endif
            for (unsigned j=0; j<count[i]; ++j) scalar(*pending[i][j]);
            count[i] = 0;
        }
    }
};
}
}

} // namespace SimulatorSandbox
