#pragma once
#include "gas/duct.hpp"

namespace SimulatorSandbox {

namespace cycle {
// A junction is a finite 0D volume with any number of incident restrictions.
// Each link is evaluated once from the same boundary snapshot, including
// reverse flow. Duct interior fluxes and wall reflections use the same dt.
template<class T>
class ExchangeNetwork {
public:
    using Id = std::size_t;
    struct Ends { Id left, right; };
    struct Link {
        Id a, b;
        T area_m2, discharge;
        bool oneWay;
        T transferred_kg{};
        Parcel<T> last{};
        bool choked{};
        T fresh_kg{};
        // Integrated over the entire most recent advance, including reversals.
        Parcel<T> net{};
        T forward_kg{}, forwardImpulse_Ns{}, shaft_J{};
        T head_J_kg{}, efficiency{1};
        T head_Pa{}, compliance_kg_Pa{};
        double jetImpulse_Ns{}, signedMass_kg{};
    };

    Id volume(const Charge<T>& charge, bool fixed = false, T freshFraction = 0) {
        if (!(freshFraction >= 0 && freshFraction <= 1)) throw std::invalid_argument("Invalid fresh fraction");
        auto parcel = Parcel<T>::from(charge);
        parcel.fresh_kg = freshFraction*charge.mass_kg();
        const auto gas = GasState<T>::read(parcel,charge.volume_m3());
        nodes.push_back({{charge.volume_m3(),parcel,gas},fixed});
        return nodes.size()-1;
    }
    Ends attach(Duct<T> duct) {
        duct.stableStep();
        const auto id = ducts.size(), left = nodes.size();
        nodes.push_back({duct.cell(0),false,id,1,duct.inletArea()});
        nodes.push_back({duct.cell(duct.size()-1),false,id,-1,duct.outletArea()});
        ducts.push_back(std::move(duct));
        return {left,left+1};
    }
    // Cold subdivision at the owner's density, composition and energy per
    // unit mass. Never initialize new cells from a second ambient charge.
    template<class Geometry>
    Ends splitRunner(Id owner, const Geometry& geometry, T targetDx, T sweptReserve = 0,
                     const DuctProfile* profile = nullptr, bool finalStub = false) {
        const auto& original = nodes.at(owner);
        const T length = geometry.length_m;
        if (original.direction || original.fixed || !(targetDx > 0 && std::isfinite(targetDx)
            && sweptReserve >= 0 && length > 0 && length/targetDx <= 65536))
            throw std::invalid_argument("Invalid runner allocation");
        Duct<T> duct(length,geometry.inlet_m2,geometry.outlet_m2,
                     std::max(Id(2),Id(std::ceil(length/targetDx))),Duct<T>::Ends::closed,profile);
        auto residual = original.state;
        double used = 0;
        for (Id i = 0; i < duct.size(); ++i) {
            const T volume = duct.cell(i).volume;
            Parcel<T> portion;
            portion.add(original.state.parcel,volume/original.state.volume);
            duct.set(i,portion);
            used += volume;
        }
        residual.volume = T(double(original.state.volume)-used);
        if (finalStub) {
            if (sweptReserve || std::abs(residual.volume) > 256*std::numeric_limits<T>::epsilon()*original.state.volume)
                throw std::invalid_argument("Open exhaust does not close its volume");
            // Replace the now empty lump by a real outlet cell. No
            // artificial collector or duplicate inventory at this ID.
            auto ends = attach(std::move(duct));
            nodes[owner] = std::move(nodes.back());
            nodes.pop_back();
            ends.right = owner;
            return ends;
        }
        if (!(residual.volume > sweptReserve + 32*std::numeric_limits<T>::epsilon()*original.state.volume))
            throw std::invalid_argument("Runner exceeds available shared volume");
        residual.parcel = {};
        residual.parcel.add(original.state.parcel,residual.volume/original.state.volume);
        residual.gas = GasState<T>::read(residual.parcel,residual.volume,residual.gas.kelvin);
        const auto ends = attach(std::move(duct));
        nodes[owner].state = residual;
        return ends;
    }

    T displace(Id id, T nextVolume, T heat_J = 0, double change = std::numeric_limits<double>::quiet_NaN()) {
        auto& node = nodes.at(id);
        if (node.fixed || node.direction) throw std::invalid_argument("Expected moving chamber");
        auto& state = node.state;
        if constexpr (std::is_same_v<T,float>) {
            if (std::abs(change) < .001*state.volume) {
                const double gamma = state.gas.gamma;
                const double pressure = state.gas.pressure+(gamma-1)*heat_J/state.volume;
                const auto work = smallVolumeWork(pressure,gamma,state.volume,change);
                state.parcel.energy_J = T(double(state.parcel.energy_J)+heat_J-work);
                state.volume = nextVolume;
                state.gas = GasState<T>::read(state.parcel,nextVolume,state.gas.kelvin);
                return T(work);
            }
        }
        Charge<T> charge(state.parcel.kg,state.volume,state.gas.kelvin);
        if (heat_J) charge.addHeat(heat_J);
        charge.displace(nextVolume);
        const auto work = state.parcel.energy_J+heat_J-charge.energy_J();
        state.parcel.energy_J = charge.energy_J();
        state.volume = nextVolume;
        state.gas = GasState<T>::read(state.parcel,nextVolume,charge.temperature_K());
        return work;
    }
    Id connect(Id a, Id b, T area, T discharge = T(1), bool reed = false) {
        if (a == b || a >= nodes.size() || b >= nodes.size() || !(area >= 0 && std::isfinite(area)
             && discharge >= 0 && discharge <= 1)) throw std::invalid_argument("Invalid gas link");
        links.push_back({a,b,area,discharge,reed});
        return links.size()-1;
    }
    // A cam curtain, piston port or throttle supplies its instantaneous area.
    void opening(Id id, T area) {
        if (!(area >= 0 && std::isfinite(area))) throw std::invalid_argument("Invalid opening");
        links.at(id).area_m2 = area;
    }
    void compressor(Id id, T work_J_kg, T efficiency) {
        auto& link = links.at(id);
        if (!(work_J_kg >= 0 && std::isfinite(work_J_kg) && efficiency > 0 && efficiency <= 1))
            throw std::invalid_argument("Invalid impeller head");
        link.head_J_kg = work_J_kg;
        link.efficiency = efficiency;
    }
    // Install a conserved chamber state after displacement, reaction or
    // injection. Mixing at valve opening preserves U and every species.
    void chamber(Id id, const Parcel<T>& parcel, T volume) {
        auto& n = nodes.at(id);
        if (n.fixed || n.direction || parcel.momentum_Ns != 0 ||
            !(parcel.fresh_kg >= 0 && parcel.fresh_kg <= parcel.mass()*(1+128*std::numeric_limits<T>::epsilon())))
            throw std::invalid_argument("Invalid chamber inventory");
        n.state = {volume,parcel,GasState<T>::read(parcel,volume,n.state.gas.kelvin)};
    }
    const Link& link(Id id) const { return links.at(id); }
    const auto& cell(Id id) const { return nodes.at(id).state; }
    T wallImpulse_Ns() const {
        T sum = reaction;
        for (const auto& duct : ducts) sum += duct.wallImpulse_Ns();
        return sum;
    }
    Parcel<T> inventory() const {
        Parcel<T> sum;
        for (const auto& n : nodes) if (!n.direction && !n.fixed) sum.add(n.state.parcel);
        for (const auto& duct : ducts) sum.add(duct.inventory());
        return sum;
    }

    const auto& runners() const { return ducts; }
    std::size_t cellCount() const {
        std::size_t sum = 0;
        for (const auto& duct : ducts) sum += duct.size();
        return sum;
    }
    bool remesh(T spacing, std::size_t reduction = 0) {
        std::vector<std::pair<Id,Duct<T>>> changes;
        for (Id i=0; i<ducts.size(); ++i) {
            const auto initial = ducts[i].countFor(spacing);
            const auto count = initial-std::min(reduction,initial-2);
            if (count != ducts[i].size()) changes.emplace_back(i,ducts[i].resized(count));
        }
        if (changes.empty()) return false;
        // Validate every replacement before publishing any new faces.
        for (auto& [i,duct] : changes) ducts[i] = std::move(duct);
        syncEnds();
        return true;
    }
    const auto& connections() const { return links; }
    // Only the open atmosphere follows an altitude change. Finite
    // reservoirs and trapped charges must respond through the ports.
    void setAtmosphere(T pressure_Pa, T kelvin) {
        for (auto& node : nodes) if (node.fixed) {
            auto& cell = node.state;
            const Mixture<T> mix(cell.parcel.kg);
            const T mass = pressure_Pa*cell.volume/(mix.R()*kelvin);
            const T ratio = mass/cell.parcel.mass();
            auto next = cell.parcel;
            for (auto& m : next.kg) m *= ratio;
            next.fresh_kg *= ratio;
            next.momentum_Ns = 0;
            next.energy_J = mass*mix.u(kelvin);
            cell = {cell.volume,next,GasState<T>::read(next,cell.volume,kelvin,mix)};
        }
    }
    // Interpolate (2/(g+1))^(g/(g-1)) at six equally spaced gamma
    // values from 1.14 through 1.56, centered at 1.35.
    static T sonicRatio(T g) {
        const T z=g-T(1.35);
        if (std::abs(z)>T(.21)) {
            // Near unity the large exponent amplifies a rounded float base.
            const double gamma=g;
            return T(std::pow(2/(gamma+1),gamma/(gamma-1)));
        }
        return T(.53685122000)+z*(T(-.17440294326)+z*(T(.06139449643)+z*(
               T(-.02259866038)+z*(T(.00863751480)-z*T(.00333550867)))));
    }
    // Compute 1-ratio^((g-1)/g) directly to avoid cancellation near
    // equal pressures. For ratio >= .5 the atanh series has q <= 1/3.
    static T jetHead(T ratio,T g) {
        if (ratio<T(.5) || g>T(1.6)) return 1-std::pow(ratio,(g-1)/g);
        const T q=(1-ratio)/(1+ratio), q2=q*q;
        const T logInv=2*q*(1+q2*(T(1./3)+q2*(T(.2)+q2*(T(1./7)+q2*(T(1./9)+q2*T(1./11))))));
        const T x=(g-1)/g*logInv;
        return x*(1-x*(T(.5)-x*(T(1./6)-x*(T(1./24)-x*(T(1./120)-x*(T(1./720)-x*T(1./5040)))))));
    }
    enum class Recovery { automatic, scalar };
    bool advance(T duration, DuctPhase<T> phase = {}, Recovery recovery = Recovery::automatic) {
        if (!(duration >= 0 && std::isfinite(duration))) throw std::invalid_argument("Invalid interval");
        if (phase) {
            const auto cells = cellCount();
            if (phase.before.size() != links.size() || phase.after.size() != links.size() ||
                phase.left.size() < cells || phase.right.size() < cells)
                throw std::invalid_argument("Incomplete gas exchange history");
        }
        const bool fast=std::is_same_v<T,float> && phase.combineTransfers && phase.fastNozzles;
        // Only at the two-cell floor on a free interactive shaft. Keep the
        // wave and summed donor bounds independent, including during replay.
        const bool coarse=fast && !ducts.empty() && cellCount()==2*ducts.size();
        const T withdrawal=coarse ? T(.12) : T(.08);
        bool compressing=false;
        bool accepted = true;
        // Parallel valves share the physical section of their runner.
        for (auto& n : nodes) n.openArea = 0;
        for (auto& link : links) {
            link.net = {};
            compressing |= link.head_J_kg>0;
            link.forward_kg = link.forwardImpulse_Ns = link.shaft_J = 0;
            nodes[link.a].openArea += link.area_m2;
            nodes[link.b].openArea += link.area_m2;
        }
        for (auto& n : nodes) n.scale = n.openArea > n.section ? n.section/n.openArea : T(1);
        typename Duct<T>::Batch batch(recovery == Recovery::automatic);
        T elapsed = 0;
        unsigned transfers = 0;
        while (elapsed < duration) {
            T dt = duration-elapsed;
            if (!phase) for (auto& duct : ducts) dt = std::min(dt,duct.prepareStep(coarse));
            for (auto& n : nodes) { n.outgoing = n.activeArea = 0; n.net = {}; n.receivedFlux = false; }
            for (auto& link : links) {
                link.last = {};
                link.choked = false;
                link.compliance_kg_Pa = 0;
                const auto& a = cell(link.a).gas;
                const auto& b = cell(link.b).gas;
                if (!link.area_m2) continue;
                if (phase) {
                    // Integrate the simulated, signed transfer per radian
                    // over the actual angle, split at a history sample.
                    const auto i = std::size_t(&link-links.data());
                    const auto& first = phase.before[i];
                    const auto& second = phase.after[i];
                    const T rate = T((phase.before_rad*first.mass+phase.after_rad*second.mass)/duration);
                    if (!rate || (rate < 0 && link.oneWay)) continue;
                    auto& donor = nodes[rate > 0 ? link.a : link.b];
                    const auto& parcel = donor.state.parcel;
                    const auto& gas = donor.state.gas;
                    donor.outgoing += std::abs(rate);
                    link.last.add(parcel,rate/parcel.mass());
                    link.last.energy_J += rate*gas.pressure/gas.density;
                    link.last.momentum_Ns = T((phase.before_rad*first.impulse+phase.after_rad*second.impulse)/duration);
                    continue;
                }
                T delivered = a.pressure, compression = 1;
                if (link.head_J_kg) {
                    // Frozen upstream cp. Only forward flow takes shaft work.
                    const T exponent = a.gamma/(a.gamma-1);
                    const T heating = link.head_J_kg*a.density/(a.pressure*exponent);
                    delivered *= std::pow(1+link.efficiency*heating,exponent);
                    compression = delivered/a.pressure/(1+heating);
                }
                // A stream approaching an exit can still discharge at
                // equal static pressures. Recover only outward velocity
                // head, never that of a jet travelling away from the face.
                const auto total = [&](Id id, T pressure) {
                    const auto& node = nodes[id];
                    const auto& u = node.state.gas;
                    if (node.direction*u.speed >= 0) return pressure;
                    const T factor = 1+(u.gamma-1)*u.speed*u.speed/(2*u.sound*u.sound);
                    const T e=u.gamma/(u.gamma-1);
                    const T y=factor-T(1);
                    if (fast && y<T(.04) && e<T(7))
                        return pressure*(1+e*y*(1+(e-1)*y*T(.5)*(1+(e-2)*y/T(3)*
                               (1+(e-3)*y/T(4)*(1+(e-4)*y/T(5))))));
                    return pressure*std::pow(factor,e);
                };
                const T left = total(link.a,delivered), right = total(link.b,b.pressure);
                const bool reverse = right > left;
                if (reverse && link.oneWay) continue;
                const T throat = link.area_m2*std::min(nodes[link.a].scale,nodes[link.b].scale);
                nodes[link.a].activeArea += throat*link.discharge;
                nodes[link.b].activeArea += throat*link.discharge;
                if (left == right) continue;
                auto& donor = nodes[reverse ? link.b : link.a];
                const auto& up = donor.state.gas;
                const T down = reverse ? left : right;
                // Frozen local gamma, ideal isentropic nozzle, sonic throat
                // below the critical static-to-stagnation pressure ratio.
                const T g = up.gamma;
                const T factor = donor.direction*up.speed < 0 ?
                    1+(g-1)*up.speed*up.speed/(2*up.sound*up.sound) : T(1);
                const T p0 = reverse ? right : left;
                const T rho0 = up.density*(reverse ? T(1) : compression)*
                    (factor == 1 ? T(1) : fast ? p0/((reverse ? b.pressure : delivered)*factor) :
                     std::pow(factor,T(1)/(g-1)));
                const T critical = fast ? sonicRatio(g) : std::pow(2/(g+1),g/(g-1));
                const T ratio = std::max(critical,down/p0);
                const bool supersonic = donor.direction*up.speed <= -up.sound;
                link.choked = supersonic || down/p0 <= critical;
                // Near equilibrium, a finite plug of gas cannot flow past
                // zero head in an inertia-free nozzle. Bound the common
                // posting using dp/dm = gamma R T / V on each finite side.
                if (!link.choked) {
                    const auto inverse = [&](Id id) {
                        const auto& n = nodes[id];
                        return n.fixed ? T(0) : n.state.gas.gamma/n.state.volume;
                    };
                    const T slope = (inverse(link.a)+inverse(link.b))*p0/rho0;
                    if (slope > 0) {
                        link.head_Pa = left-right;
                        link.compliance_kg_Pa = 1/slope;
                    }
                }
                // At a supersonic exit all characteristics point out of
                // the duct. Extrapolate the incident stream. Expanding it
                // through a second sonic throat removes too much mass
                // and too little momentum from the last cell.
                const T head = fast ? jetHead(ratio,g) : 1-std::pow(ratio,(g-1)/g);
                const T jet = supersonic ? std::abs(up.speed) : std::sqrt(2*g/(g-1)*p0/rho0*head);
                const T density = supersonic ? up.density : fast ? rho0*ratio/(1-head) :
                                  rho0*std::pow(ratio,T(1)/g);
                const T rate = throat*link.discharge*density*jet;
                if (!std::isfinite(rate)) throw std::runtime_error("Invalid nozzle flow");
                donor.outgoing += rate;
                const T signedRate = reverse ? -rate : rate;
                const auto& parcel = donor.state.parcel;
                link.last.add(parcel,signedRate/parcel.mass());
                link.last.energy_J += signedRate*up.pressure/up.density;
                link.last.momentum_Ns = rate*jet;
            }
            // Limit the common interval by the SUM of all withdrawals.
            // Reserve inventory for the simultaneous interior CFL flux.
            for (const auto& n : nodes)
                if (n.outgoing > 0 && !n.fixed)
                    dt = std::min(dt,withdrawal*n.state.parcel.mass()/n.outgoing);
            if (!(elapsed+dt > elapsed)) throw std::runtime_error("Network substep underflow");
            // Replay integrates the signed flux over a phase interval. Keep
            // each donor-limited transfer live, but fit the interior once
            // at its end. Refit early to replenish small end cells.
            const bool project = phase && (!phase.combineTransfers || elapsed+dt >= duration || ++transfers >= 4);
            if (project) transfers = 0;
            if (!phase) {
                for (const auto& n : nodes) if (n.direction)
                    ducts[n.duct].setOpenArea(n.direction > 0,n.activeArea);
                for (auto& duct : ducts) duct.advancePrepared(dt,batch);
                batch.finish(); // Every end pressure must include its interior wave.
            }
            // The interior wave may supply or remove pressure head during
            // this same interval. Include it before limiting the nozzle.
            const auto wave = [&](Id id) {
                const auto& n = nodes[id];
                if (!n.direction) return T(0);
                const auto& duct = ducts[n.duct];
                return duct.cell(n.direction > 0 ? 0 : duct.size()-1).gas.pressure-n.state.gas.pressure;
            };
            const auto capacity = [&](const Link& link) {
                const T head = link.head_Pa+wave(link.a)-wave(link.b);
                return std::max(T(0),link.head_Pa>0 ? head : -head)*link.compliance_kg_Pa;
            };
            // A long step can see both an inlet and an outlet flow in
            // each compressor chamber. Predict the simultaneous exchange
            // before posting anything, using the original head limits.
            const bool predict=coarse && compressing && !phase && dt>=T(20e-6);
            if (predict) {
                for (auto& n : nodes) n.predicted_kg=0;
                for (const auto& link : links) {
                    if (!link.area_m2 || (nodes[link.a].direction && nodes[link.b].direction)) continue;
                    T moved=dt*link.last.mass();
                    if (link.compliance_kg_Pa) {
                        const T cap=capacity(link);
                        moved=std::clamp(moved,-cap,cap);
                    }
                    nodes[link.a].predicted_kg-=moved;
                    nodes[link.b].predicted_kg+=moved;
                }
            }
            for (auto& link : links) {
                if (!link.area_m2) continue;
                Parcel<T> transfer;
                T interval = dt;
                if (link.compliance_kg_Pa) {
                    T available=capacity(link);
                    const T rate = std::abs(link.last.mass());
                    const auto& a=nodes[link.a];
                    const auto& b=nodes[link.b];
                    if (predict && link.head_J_kg>0 && link.head_Pa>0 && !a.direction && !b.direction) {
                        // Remove this link's own contribution. Only other
                        // flows change its incident pressure at mid-step.
                        // Under-relax the midpoint estimate by 15% (see
                        // the convergence sweep in worker-latency.md).
                        // The actual nozzle rate and donor bounds still apply.
                        const T own=std::min(dt*rate,available);
                        const auto slope=[](const Node& n) {
                            const auto& g=n.state.gas;
                            return n.fixed ? T(0) : g.gamma*g.pressure/(n.state.volume*g.density);
                        };
                        const T change=slope(a)*(a.predicted_kg+own)-slope(b)*(b.predicted_kg-own);
                        available=std::max(T(0),available+T(.425)*change*link.compliance_kg_Pa);
                    }
                    if (rate*dt > available) interval = available/rate;
                }
                transfer.add(link.last,interval);
                link.last = transfer;
                const T moved = transfer.mass();
                if (!moved) continue;
                link.transferred_kg += moved;
                link.signedMass_kg += moved;
                link.jetImpulse_Ns += transfer.momentum_Ns;
                link.fresh_kg += transfer.fresh_kg;
                link.net.add(transfer);
                post(nodes[link.a],transfer,-1);
                if (moved > 0) {
                    link.forward_kg += moved;
                    link.forwardImpulse_Ns += transfer.momentum_Ns;
                    const T work = moved*link.head_J_kg;
                    link.shaft_J += work;
                    transfer.energy_J += work;
                }
                post(nodes[link.b],transfer,1);
            }
            for (auto& n : nodes) {
                if (n.fixed) continue;
                if (!n.receivedFlux) continue;
                if (n.direction) {
                    auto& duct = ducts[n.duct];
                    const Id i = n.direction > 0 ? 0 : duct.size()-1;
                    // Projection recovers both end states along with the interior.
                    if (project) duct.cells[i].parcel.add(n.net);
                    else duct.post(i,n.net,batch);
                } else {
                    n.state.parcel.add(n.net);
                    n.state.parcel.finishTransport();
                    batch.add(n.state);
                }
            }
            batch.finish();
            if (project && !projectAll(phase,dt/(duration-elapsed),recovery)) {
                auto samples = phase;
                for (auto& duct : ducts) {
                    if (!duct.project(samples,dt/(duration-elapsed),recovery == Recovery::automatic)) {
                        accepted = false;
                        for (auto i : {std::size_t{},duct.size()-1}) duct.set(i,duct.cell(i).parcel);
                        duct.advance(dt);
                    }
                    samples.left = samples.left.subspan(duct.size());
                    samples.right = samples.right.subspan(duct.size());
                }
            }
            syncEnds();
            elapsed += dt;
        }
        return accepted;
    }

private:
    void syncEnds() {
        for (auto& n : nodes) if (n.direction) {
            const auto& duct = ducts[n.duct];
            n.state = duct.cell(n.direction > 0 ? 0 : duct.size()-1);
        }
    }
    // Let short runners share SIMD lanes. A failed recovery cannot
    // commit a partial network. Retry per runner to isolate the failure.
    bool projectAll(DuctPhase<T> samples, T progress, Recovery recovery) {
        typename Duct<T>::Batch batch(recovery == Recovery::automatic);
        try {
            for (auto& duct : ducts) {
                if (!duct.prepareProjection(samples,progress,batch)) return false;
                samples.left = samples.left.subspan(duct.size());
                samples.right = samples.right.subspan(duct.size());
            }
            batch.finish();
        } catch (const std::out_of_range&) {
            return false;
        } catch (const std::invalid_argument&) {
            return false;
        }
        for (auto& duct : ducts) duct.commitProjection();
        return true;
    }
    struct Node {
        typename Duct<T>::Cell state;
        bool fixed;
        Id duct{};
        int direction{}; // positive means incoming jet travels along +x
        T section = std::numeric_limits<T>::infinity();
        T openArea{}, scale{};
        T outgoing{}, activeArea{}, predicted_kg{};
        Parcel<T> net{};
        bool receivedFlux{};
    };
    std::vector<Node> nodes;
    std::vector<Link> links;
    std::vector<Duct<T>> ducts;
    T reaction{};

    void post(Node& n, const Parcel<T>& transfer, int sign) {
        if (n.fixed) return;
        n.receivedFlux = true;
        auto local = transfer;
        // A 0D plenum arrests the jet. A bend redirects momentum into the
        // duct axis. Total transported enthalpy includes the kinetic part.
        local.momentum_Ns *= T(sign*n.direction);
        n.net.add(local,T(sign));
        reaction += local.momentum_Ns*T(sign);
    }
};
}

} // namespace SimulatorSandbox
