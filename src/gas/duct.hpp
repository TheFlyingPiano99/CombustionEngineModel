#pragma once
#include "gas/cycle_charge.hpp"
#include "gas/state_batch.hpp"
#include "engine/duct_profile.hpp"
#include <cstdint>
#include <optional>
#include <span>
#include <vector>
#if defined(_M_X64)
#include <xmmintrin.h>
#endif

namespace SimulatorSandbox {

namespace cycle {
// Extensive conserved state, also used for integrated, signed face transfers.
// Energy includes axial kinetic energy. A stationary wall supplies impulse only.
template<class T>
struct Parcel {
    Masses<T> kg{};
    T momentum_Ns{}, energy_J{};
    T fresh_kg{}; // passive tracer, already included in species masses

    T mass() const { return std::accumulate(kg.begin(),kg.end(),T{}); }
    // Transport advances the passive tracer and the individual species
    // independently. In an all-fresh cell their float sums can drift
    // apart over many small transfers. Correct only positive roundoff
    // within the existing inventory tolerance after a complete update.
    void finishTransport() {
        if constexpr (std::is_same_v<T,float>) {
            const T total = mass();
            if (fresh_kg > total && fresh_kg <= total*(1+128*std::numeric_limits<T>::epsilon()))
                fresh_kg = total;
        }
    }
    void add(const Parcel& other, T scale = 1) {
#if defined(_M_X64)
        if constexpr (std::is_same_v<T,float>) {
            static_assert(speciesCount==8);
            const auto factor=_mm_set1_ps(scale);
            for (int i : {0,4}) {
                const auto part=_mm_mul_ps(_mm_loadu_ps(other.kg.data()+i),factor);
                _mm_storeu_ps(kg.data()+i,_mm_add_ps(_mm_loadu_ps(kg.data()+i),part));
            }
        } else
#endif
        for (unsigned i = 0; i < speciesCount; ++i) kg[i] += scale*other.kg[i];
        momentum_Ns += scale*other.momentum_Ns;
        energy_J += scale*other.energy_J;
        fresh_kg += scale*other.fresh_kg;
    }
    static Parcel from(const Charge<T>& charge, T speed = 0) {
        return {charge.species_kg(),charge.mass_kg()*speed,charge.energy_J()+T(.5)*charge.mass_kg()*speed*speed};
    }
};

template<class T>
struct GasState {
    T density, speed, pressure, kelvin, sound, gamma;
    static GasState read(const Parcel<T>& parcel, T volume, T guess = T(300)) {
        const T m = parcel.mass();
        if (!(m > 0 && std::isfinite(m))) throw std::invalid_argument("Invalid gas inventory");
        const T speed = parcel.momentum_Ns/m;
        const auto state = Mixture<T>::recover(parcel.kg,parcel.energy_J/m-T(.5)*speed*speed,guess);
        return fromThermal(m,volume,speed,state);
    }
    static GasState read(const Parcel<T>& parcel, T volume, T guess, const Mixture<T>& mix) {
        const T m = parcel.mass(), speed = parcel.momentum_Ns/m;
        if (!(m > 0 && std::isfinite(m))) throw std::invalid_argument("Invalid gas inventory");
        const T temperature = mix.temperature(parcel.energy_J/m-T(.5)*speed*speed,guess);
        return fromThermal(m,volume,speed,{temperature,mix.cp(temperature),mix.R()});
    }
    T signal() const { return std::abs(speed)+sound; }
private:
    static GasState fromThermal(T m,T volume,T speed,typename Mixture<T>::ThermalState state) {
        const auto [temperature,cp,r] = state;
        const T gamma = cp/(cp-r);
        const T rt = r*temperature;
        if (!(rt > 0 && volume > 0)) throw std::invalid_argument("Gas volume needs a gas phase");
        return {m/volume,speed,m/volume*rt,temperature,std::sqrt(gamma*rt),gamma};
    }
};

// Two neighboring crank samples, in the same order as the network cells.
template<class T>
struct DuctPhase {
    struct Flow { double mass{}, impulse{}; };
    std::span<const Parcel<T>> left, right;
    T fraction{};
    std::span<const Flow> before, after;
    double before_rad{}, after_rad{};
    bool combineTransfers{}, fastNozzles{};
    explicit operator bool() const { return !left.empty(); }
};

template<class T>
struct GasCell {
    T volume;
    Parcel<T> parcel;
    GasState<T> gas;
};

template<class T>
class Duct {
public:
    enum class Ends { closed, periodic };
    using Cell = GasCell<T>;

    Duct(T length, T inletArea, T outletArea, std::size_t count, Ends boundaries = Ends::closed,
         const DuctProfile* profile = nullptr)
        : ends(boundaries), length_m(length), dx(length/T(count ? count : 1)) {
        if (!(std::isfinite(length+inletArea+outletArea) && dx > 0 && inletArea > 0 && outletArea > 0 &&
              count >= 2 && count <= 65536 && (ends != Ends::periodic || inletArea == outletArea)))
            throw std::invalid_argument("Invalid duct mesh");
        cells.resize(count);
        area.resize(count+1);
        flux.resize(count+1);
        acoustic.resize(count+1);
        if (profile && profile->stations.size() < 2) throw std::invalid_argument("Missing bore stations");
        if (profile) boreProfile = *profile;
        uniformArea = !profile && inletArea == outletArea;
        for (std::size_t i = 0; i <= count; ++i) {
            if (profile) {
                const double bore = profile->diameter(double(i)/count);
                area[i] = T(std::numbers::pi*bore*bore/4);
            } else area[i] = std::lerp(inletArea,outletArea,T(i)/T(count));
        }
        // A cell may straddle a shoulder or a throat. Integrate every
        // span it intersects, even when both faces have the same area.
        for (std::size_t i = 0; i < count; ++i) {
            cells[i].volume = profile ? T(profile->volume(length,double(i)/count,double(i+1)/count)) :
                                        T(.5)*dx*(area[i]+area[i+1]);
            if (!(cells[i].volume > 0 && std::isfinite(cells[i].volume)))
                throw std::invalid_argument("Invalid tube cell volume");
            effectiveLength = std::min(effectiveLength,cells[i].volume/std::max(area[i],area[i+1]));
        }
    }

    void set(std::size_t i, const Parcel<T>& inventory) {
        auto& cell = cells.at(i);
        // All species in a homogeneous duct see identical transport weights.
        // External mixing invalidates the shared coefficients immediately.
        const T mass = checkedMass(inventory);
        const T guess = cell.gas.sound > 0 ? cell.gas.kelvin : T(300);
        bool matches = uniform.has_value() && proportional(inventory.fresh_kg, freshFraction*mass);
        for (unsigned j = 0; matches && j < speciesCount; ++j)
            matches = proportional(inventory.kg[j],fractions[j]*mass);
        const auto gas = matches ? GasState<T>::read(inventory,cell.volume,guess,*uniform)
                                 : GasState<T>::read(inventory,cell.volume,guess);
        if (!initialized) {
            for (unsigned j = 0; j < speciesCount; ++j) fractions[j] = inventory.kg[j]/mass;
            freshFraction = inventory.fresh_kg/mass;
            uniform.emplace(inventory.kg);
            initialized = true;
        } else if (!matches) uniform.reset();
        cell.gas = gas;
        cell.parcel = inventory;
    }
    const Cell& cell(std::size_t i) const { return cells.at(i); }
    std::size_t size() const { return cells.size(); }
    T spacing() const { return dx; }
    std::size_t countFor(T spacing) const {
        if (!(spacing > 0 && std::isfinite(spacing) && length_m/spacing <= 65536))
            throw std::invalid_argument("Invalid duct cell spacing");
        return std::max(std::size_t(2),std::size_t(std::ceil(length_m/spacing)));
    }

    // Conservative remap. A coarse cell can contain
    // parts of several old cells with different velocities and mixtures.
    // Carry total energy including kinetic energy through the merge.
    Duct resized(std::size_t count) const {
        if (count == size()) return *this;
        Duct next(length_m,inletArea(),outletArea(),count,ends,boreProfile ? &*boreProfile : nullptr);
        const auto volume = [&](double lo,double hi) {
            if (boreProfile) return boreProfile->volume(length_m,lo,hi);
            return length_m*(hi-lo)*std::lerp(double(inletArea()),double(outletArea()),(lo+hi)*.5);
        };
        // Express both meshes on an integer grid so coincident edges
        // never create spurious slivers.
        const auto n = std::uint64_t(size()), m = std::uint64_t(count);
        const double scale = 1./(n*m);
        for (std::uint64_t i = 0; i < n; ++i) {
            const auto begin = i*m, end = begin+m;
            auto remaining = cells[i].parcel;
            Parcel<T> slope;
            if (i && i+1 < n && begin/n != (end-1)/n) {
                // Limited linear reconstruction in cumulative volume.
                // Transport the local species fractions with density.
                const auto& a = cells[i-1];
                const auto& b = cells[i];
                const auto& c = cells[i+1];
                const auto limited = [&](double x,double y,double z) {
                    const double left = (y-x*b.volume/a.volume)*2*b.volume/(a.volume+b.volume);
                    const double right = (z*b.volume/c.volume-y)*2*b.volume/(b.volume+c.volume);
                    const double centered = (z*b.volume/c.volume-x*b.volume/a.volume)*
                                            2*b.volume/(a.volume+2*b.volume+c.volume);
                    return T(left*right <= 0 ? 0 : std::copysign(
                        std::min({2*std::abs(left),2*std::abs(right),std::abs(centered)}),left));
                };
                const T mass = b.parcel.mass();
                slope.add(b.parcel,std::clamp(limited(a.parcel.mass(),mass,c.parcel.mass())/mass,T(-2),T(2)));
                slope.energy_J = limited(a.parcel.energy_J,b.parcel.energy_J,c.parcel.energy_J);
                slope.momentum_Ns = limited(a.parcel.momentum_Ns,b.parcel.momentum_Ns,c.parcel.momentum_Ns);
            }
            double previous = 0;
            for (auto j = begin/n; j*n < end; ++j) {
                const auto edge = (j+1)*n;
                auto& dest = next.cells[j].parcel;
                if (edge >= end) {
                    dest.add(remaining);
                } else {
                    const double fraction = volume(begin*scale,edge*scale)/volume(begin*scale,end*scale);
                    const T share = T(fraction-previous);
                    Parcel<T> part;
                    part.add(cells[i].parcel,share);
                    part.add(slope,share*T(.5*(previous+fraction-1)));
                    previous = fraction;
                    dest.add(part);
                    remaining.add(part,-1);
                }
            }
        }
        for (std::size_t j=0; j<count; ++j) next.set(j,next.cells[j].parcel);
        if (!uniform) next.uniform.reset();
        next.open = open;
        next.wallImpulse = wallImpulse;
        return next;
    }
    T inletArea() const { return area.front(); }
    T outletArea() const { return area.back(); }
    T wallImpulse_Ns() const { return wallImpulse; }
    Parcel<T> inventory() const {
        Parcel<T> sum;
        for (const auto& cell : cells) sum.add(cell.parcel);
        return sum;
    }
    T stableStep() const { return limits().dt; }
    // The network posts advected mass, momentum and enthalpy after this
    // step. Only the closed part of an end face reflects the stream.
    void setOpenArea(bool inlet, T section) {
        const auto side = inlet ? 0u : 1u;
        const T bore = inlet ? area.front() : area.back();
        open[side] = std::clamp(section/bore,T(0),T(1));
    }
private:
    static bool proportional(T actual,T expected) {
        return std::abs(actual-expected) <= 8*std::numeric_limits<T>::epsilon()*expected;
    }
    struct Limits { T dt, wave; bool smooth; };
    template<class> friend class ExchangeNetwork;
    // Only the open section changes between the network CFL scan and fluxes.
    Limits prepared{};
    T prepareStep(bool coarse) { prepared = limits(coarse); return prepared.dt; }
    using Batch = detail::StateBatch<T>;
    static T checkedMass(const Parcel<T>& p) {
        const T mass = p.mass();
        if (!(p.fresh_kg >= 0 && p.fresh_kg <= mass*(1+T(128)*std::numeric_limits<T>::epsilon())))
            throw std::invalid_argument("Invalid fresh tracer mass");
        return mass;
    }
    void post(std::size_t i,const Parcel<T>& delta,Batch& batch) {
        auto& cell = cells[i];
        auto next = cell.parcel;
        next.add(delta);
        next.finishTransport();
        if (uniform) {
            set(i,next); // Recheck the composition before sharing coefficients.
        } else {
            checkedMass(next);
            cell.parcel = next;
            batch.add(cell);
        }
    }
    void advancePrepared(T dt,Batch& batch) {
        if (prepared.smooth) acousticStep(dt,prepared.wave);
        else step(dt,batch);
    }
    Limits limits(bool coarse=false) const {
        // Two-cell runners always use the conservative nonsmooth branch.
        if (cells.size()==2) {
            const T signal=std::max(cells[0].gas.signal(),cells[1].gas.signal());
            if (!(cells[0].gas.sound>0 && cells[1].gas.sound>0))
                throw std::logic_error("Uninitialized duct cell");
            const T courant=coarse ? T(.6) : T(.4);
            return {courant*std::min(dx,effectiveLength)/signal,signal,false};
        }
        T signal = 0, speed = 0;
        T low = cells.front().gas.pressure, high = low;
        T light = cells.front().gas.density, heavy = light;
        for (const auto& c : cells) {
            if (!(c.gas.sound > 0)) throw std::logic_error("Uninitialized duct cell");
            signal = std::max(signal,c.gas.signal());
            speed = std::max(speed,std::abs(c.gas.speed));
            low = std::min(low,c.gas.pressure);
            high = std::max(high,c.gas.pressure);
            light = std::min(light,c.gas.density);
            heavy = std::max(heavy,c.gas.density);
        }
        // Keep the conservative limit at large pressure ratios, high speeds
        // and in tapered ducts. Small perturbations permit longer steps.
        const bool smooth = uniform && uniformArea && cells.size() >= 4 &&
            high < T(1.05)*low && heavy < T(1.05)*light && speed < T(.025)*signal;
        const T cfl = smooth ? T(.75) : T(.4);
        // The extra area ratio bounds outward flux on strongly tapered cells.
        return {cfl*std::min(dx,effectiveLength)/signal, signal, smooth};
    }
public:
    template<class Observe>
    void advance(T duration, Observe&& observe) {
        if (!(duration >= 0 && std::isfinite(duration))) throw std::invalid_argument("Invalid duct interval");
        T elapsed = 0;
        while (elapsed < duration) {
            const auto limit = limits();
            const T dt = std::min(duration-elapsed,limit.dt);
            if (!(elapsed+dt > elapsed)) throw std::runtime_error("Duct substep underflow");
            if (limit.smooth) acousticStep(dt,limit.wave);
            else {
                Batch batch;
                step(dt,batch);
                batch.finish();
            }
            elapsed += dt;
            observe(elapsed);
        }
    }
    void advance(T duration) { advance(duration, [](T){}); }

    // At reduced fidelity the *distribution* comes from a phase average.
    // Boundary transfers remain live. Fit the shape to the actual charge
    // after posting those transfers. Commit only a fully admissible field.
    bool project(DuctPhase<T> phase, T progress, bool useBatch = true) {
        if (phase.left.size() < cells.size() || phase.right.size() < cells.size())
            throw std::invalid_argument("Incomplete duct history");
        Batch batch(useBatch);
        try {
            if (!prepareProjection(phase,progress,batch)) return false;
            batch.finish();
        } catch (const std::out_of_range&) {
            return false;
        } catch (const std::invalid_argument&) {
            return false;
        }
        commitProjection();
        return true;
    }

private:
    T projectedImpulse{};
    bool prepareProjection(DuctPhase<T> phase, T progress, Batch& batch) {
        const auto live = inventory();
        Parcel<T> basis;
        const auto n = cells.size();
        for (std::size_t i = 0; i < n; ++i) {
            auto& target = flux[i];
            target = {};
            target.add(phase.left[i],1-phase.fraction);
            target.add(phase.right[i],phase.fraction);
            basis.add(target);
        }
        const T mass = live.mass(), ref = basis.mass();
        if (!(ref > 0 && mass > 0 && live.fresh_kg >= 0)) return false;
        Masses<T> scale;
        for (unsigned j = 0; j < speciesCount; ++j)
            scale[j] = basis.kg[j] > 0 ? live.kg[j]/basis.kg[j] : live.kg[j]/ref;
        T fresh{}, spent{}, energy{};
        for (std::size_t i = 0; i < n; ++i) {
            auto& p = flux[i];
            const T prior = p.mass();
            if (!(prior > 0)) return false;
            for (unsigned j = 0; j < speciesCount; ++j)
                p.kg[j] = scale[j]*(basis.kg[j] > 0 ? p.kg[j] : prior);
            const T local = p.mass(), ratio = local/prior;
            if (!(local > 0)) return false;
            p.momentum_Ns *= ratio;
            p.energy_J *= ratio;
            p.fresh_kg = std::min(local,p.fresh_kg*ratio);
            fresh += p.fresh_kg;
            spent += local-p.fresh_kg;
            energy += p.energy_J;
        }
        // Spread the energy residual per kg. Increase tracer only in
        // non-fresh material, or decrease it in proportion to fresh mass.
        const T specific = (live.energy_J-energy)/mass;
        const bool enrich = live.fresh_kg > fresh;
        // Sum the available amounts directly. Subtracting two nearly
        // equal totals can amplify round-off in all-fresh intake ducts.
        const T available = enrich ? spent : fresh;
        const T correction = available > 0 ? std::clamp((live.fresh_kg-fresh)/available,T(-1),T(1)) : 0;
        projected.resize(n);
        T impulse{};
        for (std::size_t i = 0; i < n; ++i) {
            auto p = flux[i];
            const T local = p.mass();
            p.energy_J += local*specific;
            p.fresh_kg += correction*(enrich ? local-p.fresh_kg : p.fresh_kg);
            if (progress < 1) {
                Parcel<T> partial;
                partial.add(cells[i].parcel,1-progress);
                partial.add(p,progress);
                p = partial;
            }
            if (!(p.fresh_kg >= 0 && p.fresh_kg <= p.mass()*(1+128*std::numeric_limits<T>::epsilon())))
                return false;
            impulse += p.momentum_Ns-cells[i].parcel.momentum_Ns;
            projected[i] = {cells[i].volume,p,cells[i].gas};
            batch.add(projected[i]);
        }
        projectedImpulse = impulse;
        return true;
    }
    void commitProjection() {
        // As with the closed finite-volume step the only external force
        // on the interior is the pressure reaction of ends and walls.
        wallImpulse += projectedImpulse;
        uniform.reset();
        cells.swap(projected);
    }

private:
    Ends ends;
    std::array<T,2> open{};
    T length_m, dx, wallImpulse{};
    std::optional<DuctProfile> boreProfile;
    T effectiveLength = std::numeric_limits<T>::max();
    bool uniformArea{};
    std::vector<Cell> cells, projected;
    std::vector<T> area;
    std::vector<Parcel<T>> flux;
    Masses<T> fractions{};
    T freshFraction{};
    std::optional<Mixture<T>> uniform;
    bool initialized = false;

    // At constant composition every species and the tracer advect with
    // total mass. Only three independent flux components remain.
    struct Flow {
        T mass, momentum, energy;
        Flow operator+(Flow b) const { return {mass+b.mass,momentum+b.momentum,energy+b.energy}; }
        Flow operator-(Flow b) const { return {mass-b.mass,momentum-b.momentum,energy-b.energy}; }
        Flow operator*(T k) const { return {mass*k,momentum*k,energy*k}; }
        Flow reflected() const { return {-mass,momentum,-energy}; }
    };
    struct Face { Flow base, upwind; };
    std::vector<Face> acoustic;

    void acousticStep(T dt, T wave) {
        const T r = dt/dx, courant = r*wave;
        const auto n = cells.size();
        const auto state = [](const Cell& c) {
            return Flow{c.gas.density*c.volume,c.parcel.momentum_Ns,c.parcel.energy_J};
        };
        const auto physical = [](const Cell& c) {
            const T pv = c.gas.pressure*c.volume;
            return Flow{c.parcel.momentum_Ns,c.parcel.momentum_Ns*c.gas.speed+pv,
                        (c.parcel.energy_J+pv)*c.gas.speed};
        };
        const auto faceFlux = [&](Flow left,Flow right,Flow a,Flow b) {
            const Flow mean = (a+b)*(r/2), jump = (right-left)*(courant/2);
            return Face{mean-jump*courant,mean-jump};
        };
        auto prev = state(cells.front()), prevFlux = physical(cells.front());
        for (std::size_t i = 1; i < n; ++i) {
            const auto current = state(cells[i]), currentFlux = physical(cells[i]);
            acoustic[i] = faceFlux(prev,current,prevFlux,currentFlux);
            prev = current;
            prevFlux = currentFlux;
        }
        const auto first = state(cells.front()), firstFlux = physical(cells.front());
        const bool closed = ends == Ends::closed;
        if (closed) {
            acoustic[0] = faceFlux(first.reflected()*T(-1),first,firstFlux.reflected(),firstFlux);
            acoustic[n] = faceFlux(prev,prev.reflected()*T(-1),prevFlux,prevFlux.reflected());
        } else acoustic[0] = acoustic[n] = faceFlux(prev,first,prevFlux,firstFlux);

        // Four-point correction to the Lax-Wendroff flux. For a linear
        // acoustic characteristic this gives cubic upwind interpolation.
        // Reflect flux parity at a wall so no mass or energy crosses it.
        const T correction = (1-courant*courant)/6;
        const auto corrected = [&](std::size_t i, Flow left, Flow right) {
            return acoustic[i].base + (acoustic[i].upwind*T(2)-left-right)*correction;
        };
        auto inlet = corrected(0,closed ? acoustic[1].upwind.reflected() : acoustic[n-1].upwind,
                               acoustic[1].upwind);
        auto outlet = closed ? corrected(n,acoustic[n-1].upwind,acoustic[n-1].upwind.reflected()) : inlet;
        if (closed) {
            inlet.momentum = std::lerp(inlet.momentum,cells.front().gas.pressure*area.front()*dt,open[0]);
            outlet.momentum = std::lerp(outlet.momentum,cells.back().gas.pressure*area.back()*dt,open[1]);
            // The adjacent interior face's correction also samples the
            // end flux. Extend a free stream through the opening.
            acoustic[0].upwind = acoustic[0].upwind*(1-open[0])+firstFlux*(r*open[0]);
            acoustic[n].upwind = acoustic[n].upwind*(1-open[1])+prevFlux*(r*open[1]);
        }
        wallImpulse += inlet.momentum-outlet.momentum;
        auto left = inlet;
        for (std::size_t i = 0; i < n; ++i) {
            const auto right = i+1 == n ? outlet :
                corrected(i+1,acoustic[i].upwind,acoustic[i+2].upwind);
            const Flow change = left-right;
            auto& c = cells[i];
            for (unsigned j = 0; j < speciesCount; ++j) c.parcel.kg[j] += change.mass*fractions[j];
            c.parcel.fresh_kg += change.mass*freshFraction;
            c.parcel.finishTransport();
            c.parcel.momentum_Ns += change.momentum;
            c.parcel.energy_J += change.energy;
            c.gas = GasState<T>::read(c.parcel,c.volume,c.gas.kelvin,*uniform);
            left = right;
        }
    }

    // Use the stability ceiling of the two-point scheme rather than the
    // instantaneous Courant number. Splitting at a spark or a host boundary
    // must not change the spatial mixing operator at an unchanged state.
    // Across steep fronts recover full local Lax-Friedrichs dissipation.
    static Parcel<T> face(const Cell& a, const Cell& b, T areaTime) {
        const T wave = std::max(a.gas.signal(),b.gas.signal());
        const T jump = std::abs(a.gas.pressure-b.gas.pressure)/(a.gas.pressure+b.gas.pressure);
        const T speed = std::max(std::abs(a.gas.speed),std::abs(b.gas.speed));
        const T viscosity = std::min(wave,std::max(speed,wave*T(.4))
                                     + T(4)*(wave*jump+std::abs(a.gas.speed-b.gas.speed)));
        const T scale = T(.5)*areaTime;
        Parcel<T> f;
        f.add(a.parcel,scale*(a.gas.speed+viscosity)/a.volume);
        f.add(b.parcel,scale*(b.gas.speed-viscosity)/b.volume);
        f.momentum_Ns += scale*(a.gas.pressure+b.gas.pressure);
        f.energy_J += scale*(a.gas.speed*a.gas.pressure + b.gas.speed*b.gas.pressure);
        return f;
    }
    void step(T dt,Batch& batch) {
        for (std::size_t i = 1; i < cells.size(); ++i)
            flux[i] = face(cells[i-1],cells[i],area[i]*dt);
        if (ends == Ends::periodic) {
            flux.front() = flux.back() = face(cells.back(),cells.front(),area.front()*dt);
        } else {
            // A mirrored pair cancels every flux except axial momentum.
            // Evaluate just that component of face(), in the same order.
            const auto boundary = [dt](const Cell& c,T area,T open,T sign) {
                const T pressure = c.gas.pressure*area*dt;
                if (open == 1) return pressure;
                const T speed = sign*c.gas.speed, wave = c.gas.signal();
                const T viscosity = std::min(wave,std::max(std::abs(speed),wave*T(.4))
                    + T(4)*std::abs(speed+speed));
                const T scale = T(.5)*(area*dt);
                const T advected = scale*(speed+viscosity)/c.volume*(sign*c.parcel.momentum_Ns);
                return std::lerp(advected+advected+scale*(2*c.gas.pressure),pressure,open);
            };
            flux.front() = flux.back() = {};
            flux.front().momentum_Ns = boundary(cells.front(),area.front(),open[0],-1);
            flux.back().momentum_Ns = boundary(cells.back(),area.back(),open[1],1);
            wallImpulse += flux.front().momentum_Ns - flux.back().momentum_Ns;
        }
        for (std::size_t i = 0; i < cells.size(); ++i) {
            auto& c = cells[i];
            c.parcel.add(flux[i]);
            c.parcel.add(flux[i+1],-1);
            c.parcel.finishTransport();
            const T impulse = c.gas.pressure*dt*(area[i+1]-area[i]);
            c.parcel.momentum_Ns += impulse;
            wallImpulse += impulse;
            if (uniform) c.gas = GasState<T>::read(c.parcel,c.volume,c.gas.kelvin,*uniform);
            else batch.add(c);
        }
    }
};
}

} // namespace SimulatorSandbox
