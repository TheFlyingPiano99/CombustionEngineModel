#pragma once
#include <algorithm>
#include <numbers>
#include "editor/engine_document.hpp"
#include "ui/gui.hpp"

namespace propeller_controls {
    using Engine = CombustionEngine<float>;
    using engine_document::Document;
    constexpr float degree = std::numbers::pi_v<float> / 180.f;

    // Reset Design restores the loaded hub and its controls as one unit.
    struct Setup {
        PropellerParameters<float> propeller;
        float ratio;
        PropellerPitchMode mode;
        float rpm, offset_rad, maximumRPM;

        explicit Setup(const Document& d)
            : propeller(d.propeller), ratio(d.ratio), mode(d.pitchMode), rpm(d.governorRPM),
              offset_rad(d.commandedOffset_rad), maximumRPM(d.ranges.governorMaximum_rpm) {}

        void restore(Document& d) const {
            d.propeller = propeller;
            d.ratio = ratio;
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

    inline void apply(Engine& engine, const EngineControlInput& input, Document& d) {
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
