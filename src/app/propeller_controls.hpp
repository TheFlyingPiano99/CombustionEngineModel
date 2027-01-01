#pragma once
#include <algorithm>
#include <numbers>
#include "editor/engine_document.hpp"
#include "ui/gui.hpp"

namespace SimulatorSandbox::propeller_controls {
    using Engine = CombustionEngine<float>;
    using engine_document::Document;
    constexpr float degree = std::numbers::pi_v<float> / 180.f;

    inline float shaftStart(const Document& d) {
        for (const auto& s : d.layout.shafts)
            if (s.role == ShaftRole::propeller) return s.from_m[0];
        return 0;
    }

    inline float resizedInertia(const Document& d, float hubX) {
        // Preserve the measured hub contribution, changing only the length
        // of a solid steel extension with the drawing's output-shaft radius.
        for (const auto& s : d.layout.shafts) if (s.role == ShaftRole::propeller) {
            const float r2 = s.radius_m*s.radius_m;
            const float perMetre = .5f*std::numbers::pi_v<float>*7850*r2*r2;
            const float oldLength = std::max(.001f,d.hubX_m-s.from_m[0]);
            return d.hubShaftInertia + (hubX-d.hubX_m)*std::min(perMetre,d.hubShaftInertia/oldLength);
        }
        return d.hubShaftInertia;
    }

    inline void setShaft(Document& d, float hubX, float inertia) {
        if (d.hubX_m != hubX)
            for (auto& s : d.layout.shafts) if (s.role == ShaftRole::propeller) s.to_m[0] = hubX;
        d.hubX_m = hubX;
        d.hubShaftInertia = inertia;
    }

    // Reset Design restores the loaded hub and its controls as one unit.
    struct Setup {
        PropellerParameters<float> propeller;
        float ratio, hubX, inertia;
        PropellerPitchMode mode;
        float rpm, offset_rad, maximumRPM;

        explicit Setup(const Document& d)
            : propeller(d.propeller), ratio(d.ratio), hubX(d.hubX_m), inertia(d.hubShaftInertia), mode(d.pitchMode), rpm(d.governorRPM),
              offset_rad(d.commandedOffset_rad), maximumRPM(d.ranges.governorMaximum_rpm) {}

        void restore(Document& d) const {
            d.propeller = propeller;
            d.ratio = ratio;
            setShaft(d,hubX,inertia);
            d.pitchMode = mode;
            d.governorRPM = rpm;
            d.commandedOffset_rad = offset_rad;
            d.ranges.governorMaximum_rpm = maximumRPM;
        }
    };

    inline void capture(const Engine& engine, Document& d) {
        const auto pitch = engine.getPropellerPitchStatus();
        if (!pitch || !pitch->variablePitch) return;
        d.pitchMode = pitch->mode;
        d.governorRPM = engine.getPropellerGovernorEngineRPM();
        d.commandedOffset_rad = pitch->commandedPitchOffset_rad;
    }

    inline void setGovernorMaximum(Engine& engine, Document& d, float maximumRPM) {
        d.ranges.governorMaximum_rpm = std::max(maximumRPM, d.ranges.tachometerGreenFrom_rpm);
        d.governorRPM = std::clamp(d.governorRPM, d.ranges.tachometerGreenFrom_rpm, d.ranges.governorMaximum_rpm);
        engine.setPropellerGovernorEngineRPM(d.governorRPM);
    }

    inline void apply(Engine& engine, const ControlInput& input, Document& d) {
        if (!input.toggleGovernor && !input.pitchChange_deg && !input.governorRPMChange) return;
        const auto pitch = engine.getPropellerPitchStatus();
        if (!pitch || !pitch->variablePitch) return;
        const bool governed = pitch->mode == PropellerPitchMode::constantSpeed;
        if (input.toggleGovernor) {
            // Transfer at the present angle, ignoring any held button from the old mode.
            if (governed) engine.setPropellerCommandedPitchOffset_rad(pitch->pitchOffset_rad);
            engine.setPropellerPitchMode(governed ? PropellerPitchMode::manual : PropellerPitchMode::constantSpeed);
        } else if (governed && input.governorRPMChange != 0) {
            const float target = engine.getPropellerGovernorEngineRPM() + input.governorRPMChange;
            engine.setPropellerGovernorEngineRPM(std::clamp(target, d.ranges.tachometerGreenFrom_rpm,
                                                           d.ranges.governorMaximum_rpm));
        } else if (pitch->mode == PropellerPitchMode::manual && input.pitchChange_deg != 0) {
            engine.setPropellerCommandedPitchOffset_rad(pitch->commandedPitchOffset_rad + input.pitchChange_deg * degree);
        } else {
            return;
        }
        capture(engine, d);
    }

    inline std::optional<PropellerPitchReading> reading(const Engine& engine) {
        const auto pitch = engine.getPropellerPitchStatus();
        if (!pitch || !pitch->variablePitch) return std::nullopt;
        const float design = pitch->bladeAngle75_rad - pitch->pitchOffset_rad;
        return PropellerPitchReading{
            pitch->bladeAngle75_rad / degree, (design + pitch->commandedPitchOffset_rad) / degree,
            (design + pitch->fineStop_rad) / degree, (design + pitch->coarseStop_rad) / degree,
            design / degree, engine.getPropellerGovernorEngineRPM(), pitch->mode == PropellerPitchMode::constantSpeed};
    }
}
