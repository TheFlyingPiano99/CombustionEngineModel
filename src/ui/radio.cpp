#include "ui/radio.hpp"
#include "ui/workshop_ui.hpp"
#include "audio/radio_stations.hpp"
#include <cstdio>

namespace SimulatorSandbox {

namespace ui {
namespace {
using namespace workshop_ui;

Vector2 centerOf(Rectangle r) { return {r.x + r.width / 2, r.y + r.height / 2}; }

void drawScale(Rectangle r, Color bakelite, const workshop_radio::Tuner& tuner) {
    const bool isFM = tuner.isFM(), liveRadio = tuner.isLive();
    const auto& scale = workshop_radio::band(isFM);
    const float tuned = tuner.frequency();
    const auto at = [&](float f) { return r.x + r.width * (f - scale.low) / (scale.high - scale.low); };
    const auto centered = [&](std::string caption, float x, float y, int size, Color ink) {
        text(caption.c_str(), {x - textWidth(caption.c_str(), size) / 2, y}, size, ink);
    };
    const int major = isFM ? 2000 : 200;
    for (int f = isFM ? 87600 : 540; f <= scale.high; f += major / 10) {
        const float x = at(float(f));
        line({x, r.y}, {x, f % major == 0 ? r.y + r.height : r.y + 15}, 2, bakelite);
        if (liveRadio && f % major == 0)
            centered(std::to_string(isFM ? f / 1000 : f), x, r.y + 41, 23, bakelite);
    }
    std::string label = liveRadio ? "LIVE" : "SIMULATED";
    if (const auto* channels = tuner.channels()) {
        for (const auto& channel : *channels) {
            const float x = at(float(channel.frequency));
            line({x, r.y + 21}, {x, r.y + 34}, 4, {141, 54, 27, 255});
        }
        const auto signal = workshop_radio::reception(tuned, isFM, channels);
        if (channels->empty()) label = "NO STATIONS ON THIS BAND";
        if (signal.strength > 0) {
            const auto& channel = (*channels)[signal.station];
            label = channel.name + "  /  " + std::to_string(std::lround(channel.distanceKm)) + " km";
            if (channel.assigned) label += "  /  VIRTUAL";
        }
    } else if (!liveRadio) {
        for (int f : scale.local) {
            const auto caption = isFM ? std::to_string(f / 1000) + "." + std::to_string(f / 100 % 10)
                                      : std::to_string(f);
            centered(caption, at(float(f)), r.y + 38, 28, bakelite);
        }
    }
    if (textWidth(label.c_str(), 20) > 940) {
        while (label.size() > 1 && textWidth(label.c_str(), 20) > 900) {
            auto start = label.size() - 1;
            while (start && (label[start] & 0xc0) == 0x80) --start;
            label.resize(start);
        }
        label += "...";
    }
    centered(label, r.x + r.width / 2, r.y - 29, 20, bakelite);
    line({at(tuned), r.y - 4}, {at(tuned), r.y + 74}, 5, {150, 45, 26, 255});
}

void drawKnob(Rectangle r, Color dial, float angle) {
    const auto center = centerOf(r);
    const float radius = r.width / 2;
    circle(center, radius + 10, {171, 125, 61, 255});
    circle(center, radius, {42, 29, 23, 255});
    ring(center, radius * .72f, radius * .78f, 0, 360, 40, {111, 90, 64, 255});
    line(center, {center.x + radius * .71f * std::sin(angle), center.y - radius * .71f * std::cos(angle)}, 6, dial);
}
}

std::string Radio::action(Vector2 mouse) {
    view.update(width, height, mouse);
    auto id = view.action();
    if (id.empty() || id == "band") return id;
    const auto r = view.box(id);
    return CheckCollisionPointCircle(mouse, centerOf(r), r.width / 2) ? id : "";
}

void Radio::draw(const workshop_radio::Tuner& tuner, bool on, float supply, float volume, const std::string& message) {
    const bool lit = on && supply > .35f;
    const bool fm = tuner.isFM();
    const float tuned = tuner.frequency();
    const auto& scale = workshop_radio::band(fm);
    char frequency[32];
    if (fm) std::snprintf(frequency, sizeof(frequency), "%.2f MHz", tuned / 1000.f);
    else std::snprintf(frequency, sizeof(frequency), "%.0f kHz", tuned);
    view.style("band", "fm", fm);
    view.style("lamp", "lit", lit);
    view.style("dial", "lit", lit);
    view.show("message", lit && textWidth(message.c_str(), 16) < 310);
    view.update(width, height, mousePosition());
    const auto ticks = view.box("scale");
    const float needle = ticks.x + ticks.width * (tuned - scale.low) / (scale.high - scale.low);
    const float tuningAngle = (needle - centerOf(ticks).x) * .0055f;
    view.render([&](const Instrument& face) {
        const auto& id = face.id;
        const auto r = face.box;
        if (id == "cabinet") gradientV(r.x, r.y, r.width, r.height, face.ink, {73, 40, 28, 255});
        else if (id == "trim") border(r, 4, face.ink);
        else if (id == "speaker") rounded(r, .23f, 12, face.ink);
        else if (id == "grille") {
            for (float y = r.y; y < r.y + r.height; y += 18)
                line({r.x, y}, {r.x + r.width, y}, 7, face.ink);
        } else if (id == "dial") {
            gradientV(r.x, r.y, r.width, r.height, face.ink, {169, 140, 87, 255});
            border(r, 5, {42, 29, 23, 255});
        } else if (id == "scale") drawScale(r, face.ink, tuner);
        else if (face.kind == "knob") {
            drawKnob(r, face.ink, id == "power-knob" ? (on ? .63f : -.63f) :
                     id == "volume-knob" ? (volume - .5f) * 5 : tuningAngle);
        } else if (face.kind == "caption") {
            const char* value = id == "power-label" ? (on ? "ON" : "OFF") :
                                id == "frequency" ? frequency : id == "message" ? message.c_str() : face.label.c_str();
            text(value, {r.x - face.alignment * textWidth(value, face.fontSize), r.y}, face.fontSize, face.ink);
        } else if (id == "band") rounded(r, .3f, 8, face.ink);
        else if (id == "selector") rounded(r, .25f, 8, face.ink);
        else if (id == "lamp") circle(centerOf(r), r.width / 2, face.ink);
    });
}
}

} // namespace SimulatorSandbox
