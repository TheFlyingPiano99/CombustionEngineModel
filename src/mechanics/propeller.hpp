#pragma once
#include "layout/propeller_geometry.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <vector>

namespace SimulatorSandbox {

/*
    Thread-safe exchange between a blade element propeller on the engine's work thread and an airflow (CFD)
    solver on its own thread. The propeller publishes the forces its blade elements put on the air, averaged
    over a short interval, per annulus of the disc. The solver spreads them over its grid as an actuator disc
    and publishes back the air velocity it computes at each annulus (the induced inflow the blades see), plus
    the pressure force of the flow on the engine block. Times are simulated engine times.
    Disc frame: the propeller axis is +X (thrust direction) through (hubX, 0, 0); tangential is the direction
    of forward rotation, e_theta = (0, -z, y) / r.
*/
class PropellerAirflowCoupling {
public:
    struct DiscLoads {
        double time_s = -1;
        float hubX_m = 0;
        float discRadius_m = 0;
        float speed_rad_s = 0;
        std::vector<float> radius_m;           // annulus centres
        std::vector<float> width_m;            // annulus radial widths
        std::vector<float> axialForce_N;       // on the air, along +X
        std::vector<float> tangentialForce_N;  // on the air, along e_theta
    };

    struct DiscFlow {
        double time_s = -1;
        std::vector<float> axial_m_s;          // air velocity along +X, averaged over each annulus
        std::vector<float> tangential_m_s;     // along e_theta
        std::array<float, 3> blockForce_N{};   // pressure force of the airflow on the engine block
        std::array<float, 3> blockTorque_Nm{}; // about the block's centre
        float radiatorAirSpeed_m_s = -1;       // mean speed through the radiator cores; negative without any
    };

    void publishLoads(const DiscLoads& loads) {
        const std::scoped_lock lock(mutex);
        latestLoads = loads;
        ++loadsVersion;
    }

    // Copies the latest loads if they are newer than version; returns whether it did.
    bool readLoads(DiscLoads& loads, std::uint64_t& version) const {
        const std::scoped_lock lock(mutex);
        if (loadsVersion == version) {
            return false;
        }
        loads = latestLoads;
        version = loadsVersion;
        return true;
    }

    void publishFlow(const DiscFlow& flow) {
        const std::scoped_lock lock(mutex);
        latestFlow = flow;
        ++flowVersion;
    }

    bool readFlow(DiscFlow& flow, std::uint64_t& version) const {
        const std::scoped_lock lock(mutex);
        if (flowVersion == version) {
            return false;
        }
        flow = latestFlow;
        version = flowVersion;
        return true;
    }

private:
    mutable std::mutex mutex;
    DiscLoads latestLoads;
    DiscFlow latestFlow;
    std::uint64_t loadsVersion = 0;
    std::uint64_t flowVersion = 0;
};

/*
    Blade section polar, Reynolds-number independent (Clark Y like). Below the stall the lift grows linearly from
    the zero-lift angle and the drag follows a parabolic polar; past the stall both blend smoothly into flat plate
    coefficients (Viterna). Compressibility: Prandtl-Glauert lift growth up to Mach 0.8 and Lock's fourth power
    drag rise above the critical Mach number.
*/
template<class T>
struct AirfoilPolar {
    T liftSlope_per_rad = T(5.7);
    T zeroLiftAngle_rad = T(-0.05);
    T stallAngle_rad = T(0.24);
    T stallWidth_rad = T(0.03);
    T minimumDrag = T(0.009);
    T dragPolarFactor = T(0.012);       // Cd = Cd0 + k * Cl^2
    T flatPlateDrag = T(1.28);          // at 90 degrees
    T criticalMach = T(0.72);
    T dragRiseFactor = T(20);

    struct Coefficients {
        T lift;
        T drag;
    };

    // thicknessRatio raises the profile drag of the thick root sections.
    Coefficients evaluate(T alpha_rad, T mach, T thicknessRatio = T(0.1)) const {
        const T compressibility = T(1) / std::sqrt(T(1) - std::min(mach * mach, T(0.64)));
        const T attachedLift = liftSlope_per_rad * (alpha_rad - zeroLiftAngle_rad) * compressibility;
        const T profileDrag = minimumDrag * (T(1) + T(2) * thicknessRatio + T(60) * std::pow(thicknessRatio, T(4)));
        const T rise = std::max(T(0), mach - criticalMach);
        const T attachedDrag = profileDrag + dragPolarFactor * attachedLift * attachedLift
                               + dragRiseFactor * rise * rise * rise * rise;
        const T sine = std::sin(alpha_rad);
        const T plateLift = T(0.5) * flatPlateDrag * std::sin(T(2) * alpha_rad);
        const T plateDrag = profileDrag + flatPlateDrag * sine * sine;
        const T separated = T(1) / (T(1) + std::exp(-(std::abs(alpha_rad - zeroLiftAngle_rad / T(2)) - stallAngle_rad)
                                                    / stallWidth_rad));
        return {attachedLift + (plateLift - attachedLift) * separated,
                attachedDrag + (std::max(plateDrag, attachedDrag) - attachedDrag) * separated};
    }
};



/*
    Variable pitch hub. The blade angle is measured at 0.75 R; changing it turns every section by the same
    amount about the blade's pitch axis. A hydraulic actuator moves the blades at a limited rate between the fine
    and coarse stops (or out to the feathered angle). Modes:
    - manual: the blades go to the commanded angle,
    - constant speed: a flyweight governor drives the blades toward coarse while the propeller turns faster than
      the set speed and toward fine while it is slower (pitch rate proportional to the speed error), so the
      absorbed power follows the engine power at constant rpm,
    - feathered: the blades turn edge-on to the air and stop absorbing power.
*/
enum class PropellerPitchMode { manual, constantSpeed, feathered };

template<class T>
struct PropellerPitchControlParameters {
    static constexpr T degree = std::numbers::pi_v<T> / T(180);
    // All hubs share the same operating angles at 75% radius, independent of blade twist.
    static constexpr T minimumAngle_rad = T(0);
    static constexpr T maximumAngle_rad = T(65) * degree;
    T featheredAngle_rad = T(86) * degree;  // absolute blade angle at 0.75 R
    T actuatorRate_rad_s = T(12) * degree;
    T governorGain = T(0.02);               // pitch rate (rad/s) per propeller speed error (rad/s)

    void validate() const {
        if (!std::isfinite(featheredAngle_rad) || !(actuatorRate_rad_s > T(0))
            || !std::isfinite(actuatorRate_rad_s) || !(governorGain > T(0)) || !std::isfinite(governorGain)) {
            throw std::invalid_argument("Invalid propeller pitch control parameters");
        }
    }
};

/*
    Tractor propeller. The old parametric planforms have constant geometric pitch.
    A drawing instead stores local twist about the setting at 75% radius. Both
    share the same collective actuator and the same blade element calculation.
*/
template<class T>
struct PropellerParameters {
    T diameter_m;
    unsigned bladeCount = 3;
    T pitchToDiameter = T(0.8);
    T chordScale = T(1);
    T rootFraction = T(0.2);            // the aerodynamic blade starts here; the shank and spinner inside
    unsigned stationCount = 12;
    AirfoilPolar<T> airfoil{};
    T airDensity_kg_m3 = T(1.225);
    T speedOfSound_m_s = T(340);
    T flightSpeed_m_s = T(0);           // the test stand holds the engine still
    PropellerPitchControlParameters<T> pitchControl{};
    BladeType bladeType = BladeType::standard;
    SpinnerShape spinner = SpinnerShape::ogive;
    bool variablePitch = true;          // false: a one-piece propeller, the blades fixed at the design angle

    BladeMaterial material = BladeMaterial::aluminium;
    bool socketedWood = false; // fixed wood can use either a shared boss or separate ferrules

    void selectBlade(BladeType type) {
        bladeType = type;
        if (type == BladeType::marine) {
            diameter_m = T(.114); bladeCount = 3; pitchToDiameter = T(.085)/diameter_m;
            chordScale = 1; material = BladeMaterial::bronze;
            variablePitch = false; spinner = SpinnerShape::none;
        }
        const auto plan = prop_drawing::get(type);
        if (!plan.stations.empty()) {
            material = plan.material;
            chordScale = 1;
            pitchToDiameter = pitchRatioAt75(T(bladeSection(type, .75f).angle_deg)*pitchControl.degree);
        }
    }

    PropellerHub hubGeometry() const {
        return propellerHub(bladeCount, bladeType, float(chordScale), material, variablePitch, socketedWood);
    }

    struct BladeMass {
        T mass_kg{}, polar_kgm2{};
    };

    // Integrate all blades, including the shanks inside the aerodynamic root. The area factor
    // is the integral of the full bladeProfile thickness across unit chord.
    // Include the finite tangential extent of the section about its pitch axis
    // at design pitch. Collective changes do not rebuild the mass properties.
    BladeMass bladeMass() const {
        const T density = material == BladeMaterial::wood ? T(650)
                        : material == BladeMaterial::composite ? T(1550)
                        : material == BladeMaterial::bronze ? T(8700)
                        : material == BladeMaterial::dural ? T(2780) : T(2700);
        constexpr T areaFactor = T(10 * (.2969 * 2 / 3 - .126 / 2 - .3516 / 3 + .2843 / 4 - .1036 / 5));
        const T radius = diameter_m / T(2);
        BladeMass total;
        const auto spans = bladeSpans(bladeType);
        for (std::size_t i = 1; i < spans.size(); ++i) {
            const T start = T(spans[i-1]);
            constexpr int strips = 8;
            const T step = (T(spans[i]) - start) / T(strips);
            for (int j = 0; j < strips; ++j) {
                const T f = start + (T(j) + T(.5)) * step;
                const auto shape = bladeSection(bladeType, float(f));
                const T chord = radius * chordScale * T(shape.chordFraction);
                const T area = chord * chord * (shape.drawing == BladeType::standard
                    ? areaFactor * T(shape.thicknessRatio) : T(sectionArea(shape)));
                const T dm = T(bladeCount) * density * area * step * radius;
                total.mass_kg += dm;
                const T beta = bladeAngle(shape, pitchToDiameter);
                const T along = std::cos(beta), normal = std::sin(beta);
                T weight = 0, second = 0;
                for (int k = 0; k < 16; ++k) {
                    const float x = (k + .5f) / 16;
                    const auto [camber, half, shift] = bladeProfile(shape, x);
                    const T y = (T(x) - shape.axis)*along + camber*normal;
                    const T dy = half*normal + shift*along;
                    weight += half;
                    second += half * (y*y + dy*dy/T(3));
                }
                const T width2 = weight > 0 ? chord*chord*second/weight : T(0);
                total.polar_kgm2 += dm * ((radius*f)*(radius*f) + width2);
            }
        }
        return total;
    }

    static T pitchRatioAt75(T angle_rad) {
        return T(.75) * std::numbers::pi_v<T> * std::tan(angle_rad);
    }
    T designAngle75_rad() const {
        return std::atan(pitchToDiameter / (T(.75) * std::numbers::pi_v<T>));
    }

    void validate() const {
        pitchControl.validate();
        const auto positive = [](T value) { return std::isfinite(value) && value > T(0); };
        if (!positive(diameter_m) || bladeCount == 0 || !positive(chordScale)
            || !(pitchToDiameter >= T(0) && pitchToDiameter <= pitchRatioAt75(pitchControl.maximumAngle_rad))
            || !(rootFraction > T(0) && rootFraction < T(0.9)) || stationCount < 2 || !positive(airDensity_kg_m3)
            || !positive(speedOfSound_m_s) || !std::isfinite(flightSpeed_m_s)
            || !positive(airfoil.liftSlope_per_rad) || !positive(airfoil.stallAngle_rad)
            || !positive(airfoil.stallWidth_rad) || !positive(airfoil.minimumDrag)) {
            throw std::invalid_argument("Invalid propeller parameters");
        }
    }
};

/*
    Blade element theory: every annulus of the disc carries bladeCount blade elements. Each element sees the
    air at the relative velocity of its rotation (omega r) and of the air through the disc (the axial inflow and
    the swirl), and develops lift and drag by the section polar at its angle of attack. Thrust and torque are the
    sum of their axial and tangential components; the air receives the opposite forces.
    The inflow comes from the coupled airflow solver while it keeps up; otherwise (or before it starts) each
    annulus carries its own dynamic inflow (Pitt-Peters apparent mass), driven by the element forces against
    the momentum flux of its slipstream with Prandtl's tip loss.
*/
template<class T>
class Propeller {
public:
    explicit Propeller(const PropellerParameters<T>& parameters) : p(parameters) {
        p.validate();
        stations.resize(p.stationCount);
        updateGeometry();
    }

    void setAir(T density, T soundSpeed) {
        for (auto& s : stations) s.apparentMass_kg_m *= density / p.airDensity_kg_m3;
        p.airDensity_kg_m3 = density;
        p.speedOfSound_m_s = soundSpeed;
    }

    // Only a diameter change invalidates the wake and CFD history.
    void reconfigure(const PropellerParameters<T>& next) {
        next.validate();
        if (next.stationCount != p.stationCount || next.rootFraction != p.rootFraction)
            throw std::invalid_argument("Live blade edits require the same propeller disc");
        if (p.diameter_m != next.diameter_m) {
            // A resized disc gets a new wake, not a new shaft, engine or actuator.
            std::ranges::fill(stations, Station{});
            averagedTime_s = 0;
            setAirflowCoupling(nullptr);
        }
        p = next;
        ramFlow = 0;
        updateGeometry();
        if (!p.variablePitch) {
            pitchMode = PropellerPitchMode::manual;
            pitchOffset_rad = commandedPitchOffset_rad = T(0);
        } else {
            // A new design twist changes the offsets that reach the same absolute stops.
            setCommandedPitchOffset_rad(commandedPitchOffset_rad);
            setPitchOffset_rad(pitchOffset_rad);
        }
    }

private:
    void updateGeometry() {
        bladeProperties = p.bladeMass();
        designAngle_rad = p.designAngle75_rad();
        const T tipRadius = p.diameter_m / T(2);
        const T width = (T(1) - p.rootFraction) / T(p.stationCount);
        for (unsigned i = 0; i < p.stationCount; ++i) {
            auto& s = stations[i];
            s.fraction = p.rootFraction + (T(i) + T(0.5)) * width;
            s.radius_m = s.fraction * tipRadius;
            s.width_m = width * tipRadius;
            const auto shape = bladeSection(p.bladeType, float(s.fraction));
            s.chord_m = p.chordScale * T(shape.chordFraction) * tipRadius;
            s.thicknessRatio = T(shape.thicknessRatio);
            s.pitchAngle_rad = bladeAngle(shape, p.pitchToDiameter);
            s.area_m2 = T(2) * std::numbers::pi_v<T> * s.radius_m * s.width_m;
            s.apparentMass_kg_m = T(8) / (T(3) * std::numbers::pi_v<T>) * p.airDensity_kg_m3 * tipRadius * s.area_m2;
        }
    }

public:
    T getBladeMass_kg() const { return bladeProperties.mass_kg; }
    T getBladeInertia_kgm2() const { return bladeProperties.polar_kgm2; }
    const PropellerParameters<T>& getParameters() const { return p; }

    void setAirflowCoupling(std::shared_ptr<PropellerAirflowCoupling> coupling, T interval_s=T(.002)) {
        if (!(interval_s>0 && std::isfinite(interval_s))) throw std::invalid_argument("Invalid wake interval");
        exchangeInterval_s=interval_s;
        airflow = std::move(coupling);
        flowVersion = 0;
        flow = {};
        blockForce_N = {};
        blockTorque_Nm = {};
        radiatorAirSpeed_m_s = -1;
        airflowActive = false;
    }

    bool isAirflowCoupled() const { return airflowActive; }

    // A stationary test tank defaults to a fully submerged screw. The launch
    // supplies disc immersion and axial speed from the swivel and hull motion.
    void setWaterInflow(T wet, T axial) {
        for(auto& s:stations) {
            s.wet=std::clamp(wet,T(0),T(1));
            s.advance=axial;
        }
    }

    // Wet arc fraction at each blade station, not one density for the
    // whole disc. Average the revolutions unresolved by the water grid.
    T sampleWaterDisc(T signedDepth,T verticalScale,const auto& inflow) {
        T area{}, flow{};
        for(auto& s:stations) {
            const T f=signedDepth/std::max(T(1e-8),s.radius_m*verticalScale);
            s.wet=f>=1 ? T(1) : f<=-1 ? T(0) : std::acos(-f)/std::numbers::pi_v<T>;
            s.advance=inflow(s.radius_m);
            area+=s.area_m2*s.wet;
            flow+=s.area_m2*s.wet*s.advance;
        }
        return area>0 ? flow/area : T(0);
    }
    void waterLoads(const auto& emit) const {
        for(const auto& s:stations) if(s.wet>0) {
            const T share=T(1000)*s.wet/std::lerp(p.airDensity_kg_m3,T(1000),s.wet);
            emit(s.radius_m,s.thrust_N*share,s.tangential_N*share);
        }
    }

    // Element forces at shaft speed omega with the current inflow.
    void calculateLoads(T omega_rad_s) {
        const T sense = omega_rad_s < T(0) ? T(-1) : T(1);
        const T spin = std::abs(omega_rad_s);
        const T blades = T(p.bladeCount);
        thrust_N = torque_Nm = T(0);
        if (p.bladeType == BladeType::marine) {
            // Marine blade-element / momentum closure. The grid supplies the
            // upstream current; solve sub-grid induction at each annulus. With
            // linearised section lift, dT = 4*pi*r*rho*vi*(Va+vi)*dr gives
            // vi^2+(Va+k)*vi-k*(U*tan(beta)-Va)=0. Keep profile drag even
            // near zero slip; when towed faster than pitch speed the screw
            // can drive the shaft instead of braking it.
            for (auto& s : stations) {
                const T density = std::lerp(p.airDensity_kg_m3,T(1000),s.wet);
                const T va = sense*s.advance;
                const T u = spin*s.radius_m;
                const T beta = s.pitchAngle_rad + pitchOffset_rad;
                const T slip = u*std::tan(beta) - va;
                const T k = blades*s.chord_m*T(5.2)*spin/(8*std::numbers::pi_v<T>);
                const T b = std::abs(va)+k;
                const T vi = std::copysign((std::sqrt(b*b + T(4)*k*std::abs(slip))-b)/T(2),slip);
                const T axial = va + vi;
                const T w = std::hypot(u,axial);
                const T cl = std::clamp(T(5.2)*(beta-std::atan2(axial,u)),T(-1.25),T(1.25));
                const T cd = T(.012) + T(.024)*cl*cl;
                const T force = sense*T(.5)*density*w*s.chord_m*s.width_m*blades;
                s.thrust_N = force*(cl*u-cd*axial);
                s.tangential_N = force*(cl*axial+cd*u);
                thrust_N += s.thrust_N;
                torque_Nm -= s.radius_m*s.tangential_N;
            }
            speed_rad_s = omega_rad_s;
            return;
        }
        for (auto& s : stations) {
            // Mirrored for reverse rotation, as if the sections were symmetric.
            const T axial = sense * (p.flightSpeed_m_s + s.inflow_m_s);
            const T tangential = spin * s.radius_m - sense * s.swirl_m_s;
            const T phi = std::atan2(axial, tangential);
            const T speed2 = axial * axial + tangential * tangential;
            const auto c = p.airfoil.evaluate(s.pitchAngle_rad + pitchOffset_rad - phi,
                                              std::sqrt(speed2) / p.speedOfSound_m_s,
                                              s.thicknessRatio);
            const T load = T(0.5) * p.airDensity_kg_m3 * speed2 * s.chord_m * s.width_m * blades;
            const T cosine = std::cos(phi);
            const T sine = std::sin(phi);
            const T f = blades / T(2) * (T(1) - s.fraction) / (s.fraction * std::max(std::abs(sine), T(0.02)));
            s.tipLoss = T(2) / std::numbers::pi_v<T> * std::acos(std::exp(-f));
            const T share = airflowActive ? s.tipLoss : T(1);
            s.thrust_N = sense * share * load * (c.lift * cosine - c.drag * sine);
            s.tangential_N = sense * share * load * (c.lift * sine + c.drag * cosine);
            thrust_N += s.thrust_N;
            torque_Nm -= s.tangential_N * s.radius_m;
        }
        speed_rad_s = omega_rad_s;
    }

    // Advances the inflow and exchanges loads and flow with the airflow solver.
    void advance(T dt) {
        time_s += double(dt);
        updatePitch(dt);
        if (p.bladeType == BladeType::marine) return; // no water thrust in the hangar air grid
        for (auto& s : stations) {
            s.meanThrust_Ns += s.thrust_N * dt;
            s.meanTangential_Ns += s.tangential_N * dt;
        }
        averagedTime_s += dt;
        if (airflow && averagedTime_s >= exchangeInterval_s) {
            exchange();
        }
        if (airflowActive) {
            const T follow = -std::expm1(-dt / airflowFollowTime_s);
            for (auto& s : stations) {
                s.inflow_m_s += follow * (s.airflowInflow_m_s - s.inflow_m_s);
                s.swirl_m_s += follow * (s.airflowSwirl_m_s - s.swirl_m_s);
            }
            return;
        }
        for (auto& s : stations) {
            // Momentum theory: the annulus passes rho A (V + v) and leaves 2v of axial and 2u of swirl velocity
            // in the far wake. Semi-implicit in that momentum flux; 0.5 m/s keeps it defined at standstill.
            const T sink = T(2) * p.airDensity_kg_m3 * s.area_m2 * s.tipLoss
                           * (std::abs(p.flightSpeed_m_s + s.inflow_m_s) + T(0.5));
            const T denominator = s.apparentMass_kg_m + dt * sink;
            s.inflow_m_s = (s.apparentMass_kg_m * s.inflow_m_s + dt * s.thrust_N) / denominator;
            s.swirl_m_s = (s.apparentMass_kg_m * s.swirl_m_s + dt * s.tangential_N) / denominator;
        }
    }

    T getThrust_N() const { return thrust_N; }
    // Aerodynamic torque on the propeller about +X; opposes the rotation.
    T getTorque_Nm() const { return torque_Nm; }
    T getAbsorbedPower_W() const { return -torque_Nm * speed_rad_s; }

    // Area-weighted axial air speed through the disc (toward -X while pulling forward).
    T getMeanInflow_m_s() const {
        T flow = T(0), area = T(0);
        for (const auto& s : stations) {
            flow += s.inflow_m_s * s.area_m2;
            area += s.area_m2;
        }
        return flow / area;
    }

    std::array<T, 3> getBlockAirForce_N() const { return airflowActive ? blockForce_N : std::array<T, 3>{}; }
    std::array<T, 3> getBlockAirTorque_Nm() const { return airflowActive ? blockTorque_Nm : std::array<T, 3>{}; }
    // The mean air speed through the radiator cores in the airflow simulation, while one is running with radiators.
    std::optional<T> getRadiatorAirSpeed_m_s() const {
        return airflowActive && radiatorAirSpeed_m_s >= T(0) ? std::optional<T>(radiatorAirSpeed_m_s) : std::nullopt;
    }

    T getHubPosition_m() const { return hubX_m; }
    void setHubPosition_m(T hubX_m) { this->hubX_m = hubX_m; }

    // Pitch control. Angles are offsets from the design blade angle unless named absolute. A fixed-pitch
    // propeller has no pitch control: it stays in manual mode at the design angle.
    bool hasVariablePitch() const { return p.variablePitch; }
    void setPitchMode(PropellerPitchMode mode) {
        if (!p.variablePitch && mode != PropellerPitchMode::manual) {
            throw std::logic_error("A fixed-pitch propeller has no pitch control");
        }
        pitchMode = mode;
    }
    PropellerPitchMode getPitchMode() const { return pitchMode; }
    // Manual target, clamped to the stops.
    void setCommandedPitchOffset_rad(T offset) {
        if (!std::isfinite(offset)) {
            throw std::invalid_argument("Commanded pitch must be finite");
        }
        if (!p.variablePitch) {
            throw std::logic_error("A fixed-pitch propeller has no pitch control");
        }
        commandedPitchOffset_rad = std::clamp(offset, fineStopOffset_rad(), coarseStopOffset_rad());
    }
    T getCommandedPitchOffset_rad() const { return commandedPitchOffset_rad; }
    // Governor set speed of the propeller shaft.
    void setGovernorSpeed_rad_s(T speed) {
        if (!std::isfinite(speed) || speed <= T(0)) {
            throw std::invalid_argument("Governor speed must be positive");
        }
        governorSpeed_rad_s = speed;
    }
    T getGovernorSpeed_rad_s() const { return governorSpeed_rad_s; }
    // A pump geared to the output shaft fills a double-acting hub ram. The
    // metering valve bypasses unused delivery. A standalone hub has an integral
    // reservoir; the aircraft installations take oil from the engine gallery.
    T governorCapacity_m3_s() const {
        const T ratedSpeed = T(600) * std::numbers::pi_v<T> / T(30);
        return p.variablePitch ? ramVolumePerRad() * p.pitchControl.actuatorRate_rad_s
                               * std::min(T(1), std::abs(speed_rad_s) / ratedSpeed) : T(0);
    }
    void setGovernorSupply(std::optional<T> flow) { supply_m3_s = flow; }
    T governorDelivery_m3_s() const {
        const T capacity = governorCapacity_m3_s();
        return supply_m3_s ? std::clamp(*supply_m3_s, T(0), capacity) : capacity;
    }
    T ramFlow_m3_s() const { return ramFlow; }
    T governorTorque_Nm() const {
        // Approximate booster load: 1.4 MPa working rise at 75% efficiency.
        return std::abs(speed_rad_s) > T(.01) ? T(1.4e6) * std::abs(ramFlow) / (T(.75) * speed_rad_s) : T(0);
    }
    // Moves the blades at once, e.g. for initial conditions.
    void setPitchOffset_rad(T offset) {
        if (!std::isfinite(offset)) {
            throw std::invalid_argument("Pitch must be finite");
        }
        if (!p.variablePitch) {
            throw std::logic_error("A fixed-pitch propeller has no pitch control");
        }
        pitchOffset_rad = std::clamp(offset, fineStopOffset_rad(),
                                     pitchMode == PropellerPitchMode::feathered ? featheredOffset_rad() : coarseStopOffset_rad());
    }
    T getPitchOffset_rad() const { return pitchOffset_rad; }
    T getDesignBladeAngle75_rad() const { return designAngle_rad; }
    T fineStopOffset_rad() const { return p.pitchControl.minimumAngle_rad - designAngle_rad; }
    T coarseStopOffset_rad() const { return p.pitchControl.maximumAngle_rad - designAngle_rad; }
    T getBladeAngle75_rad() const { return getDesignBladeAngle75_rad() + pitchOffset_rad; }
    // Geometric pitch at 0.75 R over the diameter for the current blade angle.
    T getEffectivePitchToDiameter() const {
        return p.pitchRatioAt75(std::min(getBladeAngle75_rad(), T(1.55)));
    }

private:
    T featheredOffset_rad() const {
        return std::max(p.pitchControl.featheredAngle_rad - getDesignBladeAngle75_rad(),
                        coarseStopOffset_rad());
    }

    T ramVolumePerRad() const {
        // Geometrically similar hub pistons: about 15 mL per radian on the V8.
        return T(1.6e-6) * p.diameter_m * p.diameter_m * p.diameter_m;
    }

    void updatePitch(T dt) {
        ramFlow = 0;
        const T delivery = governorDelivery_m3_s();
        if (delivery <= 0 || dt <= 0) return;
        const auto& c = p.pitchControl;
        const T before = pitchOffset_rad;
        const T maxStep = delivery * dt / ramVolumePerRad();
        T step = T(0);
        T low = fineStopOffset_rad(), high = coarseStopOffset_rad();
        switch (pitchMode) {
        case PropellerPitchMode::manual:
            step = commandedPitchOffset_rad - pitchOffset_rad;
            break;
        case PropellerPitchMode::constantSpeed:
            step = c.governorGain * (std::abs(speed_rad_s) - governorSpeed_rad_s) * dt;
            break;
        case PropellerPitchMode::feathered:
            high = featheredOffset_rad();
            step = high - pitchOffset_rad;
            break;
        }
        // Coming out of feather the blades travel back to the stops at the actuator rate.
        const T target = pitchOffset_rad + std::clamp(step, -maxStep, maxStep);
        if (pitchOffset_rad > high) {
            pitchOffset_rad = std::max(high, pitchOffset_rad - maxStep);
        }
        else {
            pitchOffset_rad = std::clamp(target, low, high);
        }
        ramFlow = (pitchOffset_rad - before) * ramVolumePerRad() / dt;
    }

    struct Station {
        T wet=T(1), advance{};
        T fraction{};
        T radius_m{};
        T width_m{};
        T chord_m{};
        T thicknessRatio{};
        T pitchAngle_rad{};
        T area_m2{};
        T apparentMass_kg_m{};
        T inflow_m_s{};            // air speed through the annulus toward -X
        T swirl_m_s{};             // along e_theta
        T airflowInflow_m_s{};
        T airflowSwirl_m_s{};
        T tipLoss = T(1);
        T thrust_N{};              // on the blades, along +X
        T tangential_N{};          // on the air, along e_theta
        T meanThrust_Ns{};
        T meanTangential_Ns{};
    };

    T exchangeInterval_s = T(0.002);
    static constexpr T airflowFollowTime_s = T(0.01);
    static constexpr double airflowTimeout_s = 0.3;

    void exchange() {
        PropellerAirflowCoupling::DiscLoads loads;
        loads.time_s = time_s;
        loads.hubX_m = float(hubX_m);
        loads.discRadius_m = float(p.diameter_m / T(2));
        loads.speed_rad_s = float(speed_rad_s);
        for (auto& s : stations) {
            loads.radius_m.push_back(float(s.radius_m));
            loads.width_m.push_back(float(s.width_m));
            loads.axialForce_N.push_back(float(-s.meanThrust_Ns / averagedTime_s));
            loads.tangentialForce_N.push_back(float(s.meanTangential_Ns / averagedTime_s));
            s.meanThrust_Ns = s.meanTangential_Ns = T(0);
        }
        averagedTime_s = T(0);
        airflow->publishLoads(loads);

        if (airflow->readFlow(flow, flowVersion) && flow.axial_m_s.size() == stations.size()) {
            for (std::size_t i = 0; i < stations.size(); ++i) {
                stations[i].airflowInflow_m_s = T(-flow.axial_m_s[i]);
                stations[i].airflowSwirl_m_s = T(flow.tangential_m_s[i]);
            }
            for (std::size_t k = 0; k < 3; ++k) {
                blockForce_N[k] = T(flow.blockForce_N[k]);
                blockTorque_Nm[k] = T(flow.blockTorque_Nm[k]);
            }
            radiatorAirSpeed_m_s = T(flow.radiatorAirSpeed_m_s);
        }
        airflowActive = flow.time_s >= 0 && std::abs(time_s - flow.time_s) < airflowTimeout_s
                        && flow.axial_m_s.size() == stations.size();
    }

    PropellerParameters<T> p;
    typename PropellerParameters<T>::BladeMass bladeProperties;
    std::vector<Station> stations;
    std::shared_ptr<PropellerAirflowCoupling> airflow;
    PropellerAirflowCoupling::DiscFlow flow;
    std::uint64_t flowVersion = 0;
    bool airflowActive = false;
    PropellerPitchMode pitchMode = PropellerPitchMode::manual;
    std::optional<T> supply_m3_s;
    T ramFlow = 0;
    T designAngle_rad = T(0);
    T pitchOffset_rad = T(0);
    T commandedPitchOffset_rad = T(0);
    T governorSpeed_rad_s = T(150);
    double time_s = 0;
    T averagedTime_s = T(0);
    T hubX_m = T(0);
    T speed_rad_s = T(0);
    T thrust_N = T(0);
    T torque_Nm = T(0);
    std::array<T, 3> blockForce_N{};
    std::array<T, 3> blockTorque_Nm{};
    T radiatorAirSpeed_m_s = T(-1);
};

} // namespace SimulatorSandbox
