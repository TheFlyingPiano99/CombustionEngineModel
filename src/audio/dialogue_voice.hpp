#pragma once
#include "workshop/dialogue.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>

namespace SimulatorSandbox {

// Short voiced syllables, not sampled speech. Letter groups select a vowel
// colour; a falling pitch contour and a soft envelope keep the notes distinct.
class DialogueVoice {
public:
    explicit DialogueVoice(unsigned rate) : interval(1.f / rate) {}

    void setCue(workshop::SpeechCue cue) {
        if (!cue.letter) {
            remaining = std::min(remaining, .006f);
            serial = cue.serial;
            return;
        }
        if (serial == cue.serial) return;
        serial = cue.serial;
        const unsigned letter = unsigned(cue.letter) | 32u;
        pitch = (cue.excited ? 305.f : 248.f) + float((letter * 17 + serial * 13) % 53);
        bright = letter == 'e' || letter == 'i' ? .43f : .17f;
        round = letter == 'o' || letter == 'u' ? .6f : .34f;
        remaining = duration = .048f + .004f * (letter % 4);
    }

    float sample() {
        if (remaining <= 0) return 0;
        const float envelope = std::min({1.f, (duration - remaining) / .005f, remaining / .014f});
        phase += 2.f * std::numbers::pi_v<float> * interval * pitch * (.92f + .2f * remaining / duration);
        if (phase > 2.f * std::numbers::pi_v<float>) phase -= 2.f * std::numbers::pi_v<float>;
        remaining -= interval;
        const float voiced = std::sin(phase) + round * std::sin(2 * phase) + bright * std::sin(4 * phase);
        return .092f * envelope * voiced;
    }

private:
    std::uint32_t serial = 0;
    float interval, phase = 0, pitch = 0, bright = 0, round = 0, remaining = 0, duration = 0;
};

} // namespace SimulatorSandbox
