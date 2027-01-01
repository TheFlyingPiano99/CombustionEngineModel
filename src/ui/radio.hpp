#pragma once
#include "ui/rml_document.hpp"

namespace SimulatorSandbox {

namespace workshop_radio { class Tuner; }

namespace ui {
class Radio {
    Document view{"radio.rml"};
public:
    std::string action(Vector2 mouse);
    void draw(const workshop_radio::Tuner& tuner, bool on, float supply, float volume, const std::string& message);
};
}

} // namespace SimulatorSandbox
