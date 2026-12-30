#include "ui/gui.hpp"
#include "workshop/test_stand.hpp"
#include "world/planet_world.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <numbers>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <raylib.h>
#include <raymath.h>
#ifdef ENGINE_CHECK_OPENGL
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#endif
#ifdef ENGINE_VULKAN_VIEW
#include "ui/workshop_ui_bindings.hpp"
#endif

namespace {
    constexpr double historyWindow_s = 30.0;
    constexpr float margin = 12;
    constexpr float headerHeight = 72;             // two rows: name plate and status, then the selector plates
    constexpr float footerHeight = 40;
    constexpr std::size_t editorDialog = 6;
    constexpr std::size_t audioDialog = 4, atmosphereDialog = 5, worldDialog = 7;
    constexpr std::size_t electricButton = 7;
    constexpr bool isWorkshopDialog(std::size_t index) { return index < editorDialog || index == worldDialog; }
    constexpr bool isWorkshopButton(std::size_t index) { return index < editorDialog; }
    constexpr float leftColumnWidth = 380;
    constexpr float drivePlateHeight = 44;          // slow-crank and supercharger switches under the gauges
    constexpr float switchPlateHeight = 116;
    constexpr float lampRadius = 7;
    constexpr float starterRadius = 13;

    constexpr Color panelColor{66, 69, 70, 255};
    constexpr Color plateColor{84, 88, 89, 255};
    constexpr Color plateHighlight{137, 141, 141, 255};
    constexpr Color plateShadow{38, 40, 41, 255};
    constexpr Color engraving{14, 14, 12, 255};
    constexpr Color cream{236, 226, 190, 255};
    constexpr Color dimCream{158, 150, 122, 255};
    constexpr Color brass{163, 164, 157, 255};
    constexpr Color brassLight{205, 205, 194, 255};
    constexpr Color brassDark{62, 65, 65, 255};
    constexpr Color dialFace{240, 232, 210, 255};
    constexpr Color dialInk{37, 39, 37, 255};
    constexpr Color blueprintPaper{24, 62, 108, 255};
    constexpr Color blueprintInk{239, 248, 254, 255};
    constexpr Color rivetColor{118, 116, 104, 255};
    constexpr Color redLine{205, 45, 32, 255};
    constexpr Color greenArc{70, 160, 80, 255};
    constexpr Color lampGreen{90, 230, 100, 255};
    constexpr Color lampAmber{255, 170, 40, 255};
    constexpr Color lampRed{240, 60, 40, 255};
#ifndef ENGINE_VULKAN_VIEW
    bool windowOpen = false;
    Texture2D crackleTexture{};
    Texture2D grainTexture{};
#endif

    template<class... Args>
    const char* format(const char* pattern, Args... args) {
        static char buffer[256];
        std::snprintf(buffer, sizeof(buffer), pattern, args...);
        return buffer;
    }

    // Avoids "-0" when a tiny negative value is rounded to an integer.
    float wholeForDisplay(float value) {
        return std::abs(value) < 0.5f ? 0.0f : value;
    }

    Vector2 add(Vector2 a, Vector2 b) {
        return {a.x + b.x, a.y + b.y};
    }

    Vector2 onCircle(Vector2 center, float radius, float angle_deg) {
        const float a = angle_deg * DEG2RAD;
        return {center.x + radius * std::cos(a), center.y + radius * std::sin(a)};
    }

    // 270 degree dial from the bottom left (minimum) clockwise to the bottom right (maximum).
    float dialAngle(float value, float minimum, float maximum) {
        return 135.0f + 270.0f * std::clamp((value - minimum) / (maximum - minimum), 0.0f, 1.0f);
    }

    // Smallest 1, 2, 2.5, 4, 5, 8 x 10^n not below the value: round chart ranges.
    float niceCeiling(float value) {
        const float magnitude = std::pow(10.0f, std::floor(std::log10(value)));
        for (float step : {1.0f, 2.0f, 2.5f, 4.0f, 5.0f, 8.0f}) {
            if (value <= step * magnitude) {
                return step * magnitude;
            }
        }
        return 10 * magnitude;
    }

    // ---- Lettering: the built-in pixel font at its native size (10) or doubled (20) stays crisp ----

    enum class Align { left, center, right };

    float textWidth(const char* text, float size) {
#ifdef ENGINE_VULKAN_VIEW
        return workshop_ui::textWidth(text, size);
#else
        return MeasureTextEx(GetFontDefault(), text, size, size / 10).x;
#endif
    }

    void drawText(const char* text, float x, float y, float size, Color color, Align align = Align::left) {
        const float width = textWidth(text, size);
        if (align == Align::center) {
            x -= width / 2;
        } else if (align == Align::right) {
            x -= width;
        }
#ifdef ENGINE_VULKAN_VIEW
        workshop_ui::text(text, {std::round(x), std::round(y)}, size, color);
#else
        DrawTextEx(GetFontDefault(), text, {std::round(x), std::round(y)}, size, size / 10, color);
#endif
    }

    // Letters cut into the paint: a dark lower-right edge under the fill.
    void drawEngraved(const char* text, float x, float y, float size, Color color, Align align = Align::left) {
        drawText(text, x + 1, y + 1, size, engraving, align);
        drawText(text, x, y, size, color, align);
    }

    // Letters stamped into brass: dark with a bright lower edge.
    void drawStamped(const char* text, float x, float y, float size, Align align = Align::left) {
        drawText(text, x, y + 1, size, brassLight, align);
        drawText(text, x, y, size, engraving, align);
    }

    // ---- Panel hardware ----

#ifndef ENGINE_VULKAN_VIEW
    void drawTiled(const Texture2D& texture, Rectangle area, float alpha) {
        DrawTexturePro(texture, {area.x, area.y, area.width, area.height}, area, {0, 0}, 0, Fade(WHITE, alpha));
    }
#endif

    void drawScrew(Vector2 position, float radius) {
        DrawCircleV(add(position, {1, 1}), radius, plateShadow);
        DrawCircleV(position, radius, rivetColor);
        DrawLineEx(onCircle(position, radius * 0.8f, 225), onCircle(position, radius * 0.8f, 45), 1.5f, plateShadow);
        DrawCircleV(add(position, {-radius * 0.35f, -radius * 0.35f}), radius * 0.3f, Fade(WHITE, 0.35f));
    }

    void drawPlate(Rectangle area) {
        DrawRectangleRec({area.x + 3, area.y + 4, area.width, area.height}, Fade(BLACK, 0.35f));
        DrawRectangleRec(area, plateColor);
#ifndef ENGINE_VULKAN_VIEW
        drawTiled(crackleTexture, area, 0.10f);
        drawTiled(grainTexture, area, 0.04f);
#endif
        DrawRectangleRec({area.x, area.y, area.width, 2}, plateHighlight);
        DrawRectangleRec({area.x, area.y, 2, area.height}, plateHighlight);
        DrawRectangleRec({area.x, area.y + area.height - 2, area.width, 2}, plateShadow);
        DrawRectangleRec({area.x + area.width - 2, area.y, 2, area.height}, plateShadow);
        constexpr float inset = 8;
        for (const Vector2 corner : {Vector2{area.x + inset, area.y + inset},
                                     Vector2{area.x + area.width - inset, area.y + inset},
                                     Vector2{area.x + inset, area.y + area.height - inset},
                                     Vector2{area.x + area.width - inset, area.y + area.height - inset}}) {
            drawScrew(corner, 3.5f);
        }
    }

    // Jewel indicator lamp in a brass holder; lit lamps glow.
    void drawLamp(Vector2 position, float radius, Color color, bool on) {
        DrawCircleV(position, radius + 3, brassDark);
        DrawCircleV(position, radius + 2, brass);
        if (on) {
            DrawCircleV(position, radius * 2.6f, Fade(color, 0.10f));
            DrawCircleV(position, radius * 1.7f, Fade(color, 0.18f));
            DrawCircleV(position, radius, color);
        } else {
            DrawCircleV(position, radius, ColorBrightness(color, -0.72f));
        }
        DrawCircleV(add(position, {-radius * 0.35f, -radius * 0.35f}), radius * 0.3f, Fade(WHITE, on ? 0.7f : 0.2f));
    }

    // Bat-handle toggle switch: up is on.
    void drawToggle(Vector2 base, bool on, float scale = 1) {
        DrawCircleV(add(base, {scale, 2 * scale}), 9 * scale, Fade(BLACK, 0.5f));
        DrawPoly(base, 6, 9 * scale, 0, {150, 148, 136, 255});
        DrawCircleV(base, 6 * scale, {84, 82, 74, 255});
        const Vector2 tip{base.x, base.y + (on ? -16.0f : 16.0f) * scale};
        const Vector2 shadow{2 * scale, 2 * scale};
        DrawLineEx(add(base, shadow), add(tip, shadow), 5 * scale, Fade(BLACK, 0.45f));
        DrawLineEx(base, tip, 5 * scale, {200, 200, 190, 255});
        DrawCircleV(tip, 4.5f * scale, {226, 226, 216, 255});
        DrawCircleV(add(tip, {-1.5f * scale, -1.5f * scale}), 1.5f * scale, WHITE);
    }

    /*
        Spring-loaded three-position bat-handle switch of the inertia starter, in a red guard plate engraved ENG
        (up) and WIND (down): +1 held up, -1 held down, 0 the neutral middle (the handle points at the viewer).
    */
    void drawStarterSwitch(Vector2 base, int position) {
        DrawRectangleRounded({base.x - 10, base.y - 19, 22, 40}, 0.4f, 6, Fade(BLACK, 0.4f));
        DrawRectangleRounded({base.x - 11, base.y - 20, 22, 40}, 0.4f, 6, {120, 30, 22, 255});
        drawEngraved("ENG", base.x - 14, base.y - 19, 10, cream, Align::right);
        drawEngraved("WIND", base.x - 14, base.y + 9, 10, cream, Align::right);
        DrawCircleV(add(base, {1, 2}), 8, Fade(BLACK, 0.5f));
        DrawPoly(base, 6, 8, 0, {150, 148, 136, 255});
        DrawCircleV(base, 5, {84, 82, 74, 255});
        if (position == 0) {
            DrawCircleV(add(base, {2, 2}), 5, Fade(BLACK, 0.45f));
            DrawCircleV(base, 5, {226, 226, 216, 255});
            DrawCircleV(add(base, {-1.5f, -1.5f}), 1.8f, WHITE);
            return;
        }
        const Vector2 tip{base.x, base.y + (position > 0 ? -15.0f : 15.0f)};
        DrawLineEx(add(base, {2, 2}), add(tip, {2, 2}), 5, Fade(BLACK, 0.45f));
        DrawLineEx(base, tip, 5, {200, 200, 190, 255});
        DrawCircleV(tip, 4.5f, {226, 226, 216, 255});
        DrawCircleV(add(tip, {-1.5f, -1.5f}), 1.5f, WHITE);
    }

    Rectangle starterSwitchHitArea(Vector2 base) { return {base.x - 14, base.y - 22, 28, 44}; }

    // Red push button inside a brass guard ring; sinks while pressed.
    void drawStarterButton(Vector2 center, bool pressed) {
        DrawCircleV(add(center, {2, 3}), starterRadius + 5, Fade(BLACK, 0.45f));
        DrawCircleV(center, starterRadius + 5, brassDark);
        DrawCircleV(center, starterRadius + 3, brass);
        DrawCircleV(center, starterRadius + 1, engraving);
        const float radius = pressed ? starterRadius - 2 : starterRadius;
        DrawCircleV(center, radius, pressed ? Color{130, 28, 20, 255} : Color{190, 40, 30, 255});
        DrawCircleV(add(center, {-radius * 0.3f, -radius * 0.3f}), radius * 0.35f, Fade(WHITE, pressed ? 0.1f : 0.3f));
    }

    // ---- Round instruments ----

    struct Dial {
        float minimum;
        float maximum;
        float majorStep;
        int minorDivisions;
        float labelDivisor = 1;
        float greenFrom = 0;    // green (normal) arc; none when greenTo <= greenFrom
        float greenTo = 0;
        float redFrom = 0;      // red arc up to the maximum; none when redFrom <= minimum
    };

    void drawBezel(Vector2 center, float radius) {
        DrawCircleV(add(center, {3, 5}), radius + 9, Fade(BLACK, 0.45f));
        DrawCircleV(center, radius + 9, brassDark);
        DrawCircleV(center, radius + 7, brass);
        DrawRing(center, radius + 2, radius + 7, 190, 300, 24, brassLight);
        DrawRing(center, radius + 2, radius + 7, 10, 120, 24, Fade(brassDark, 0.8f));
        DrawCircleV(center, radius + 2, engraving);
        DrawCircleV(center, radius, dialFace);
    }

    void drawGlass(Vector2 center, float radius) {
        DrawCircleSector(center, radius, 195, 255, 24, Fade(WHITE, 0.05f));
        DrawRing(center, radius * 0.84f, radius * 0.88f, 200, 250, 16, Fade(WHITE, 0.10f));
    }

    void drawDial(Vector2 center, float radius, const Dial& dial, float labelSize) {
        const auto angle = [&](float value) { return dialAngle(value, dial.minimum, dial.maximum); };
        if (dial.greenTo > dial.greenFrom) {
            DrawRing(center, radius - 8, radius - 3, angle(dial.greenFrom), angle(dial.greenTo), 32, greenArc);
        }
        if (dial.redFrom > dial.minimum) {
            DrawRing(center, radius - 8, radius - 3, angle(dial.redFrom), angle(dial.maximum), 16, redLine);
        }
        const int count = int(std::lround((dial.maximum - dial.minimum) / dial.majorStep)) * dial.minorDivisions;
        for (int tick = 0; tick <= count; ++tick) {
            const float value = dial.minimum + dial.majorStep * float(tick) / float(dial.minorDivisions);
            const bool major = tick % dial.minorDivisions == 0;
            const float a = angle(value);
            DrawLineEx(onCircle(center, radius - 3 - radius * (major ? 0.2f : 0.1f), a), onCircle(center, radius - 3, a),
                       major ? 2.5f : 1.2f, dialInk);
            if (major) {
                const Vector2 position = onCircle(center, radius * 0.63f, a);
                drawText(format(dial.majorStep / dial.labelDivisor < 1 ? "%.1f" : "%.0f", value / dial.labelDivisor),
                         position.x, position.y - labelSize / 2, labelSize, dialInk, Align::center);
            }
        }
    }

    void drawNeedle(Vector2 center, float length, float angle_deg, float width, Color color) {
        const Vector2 tip = onCircle(center, length, angle_deg);
        const Vector2 tail = onCircle(center, length * 0.22f, angle_deg + 180);
        DrawLineEx(add(tail, {2, 3}), add(tip, {2, 3}), width, Fade(BLACK, 0.5f));
        DrawLineEx(tail, tip, width, color);
    }

    void drawHub(Vector2 center, float radius) {
        DrawCircleV(center, radius, brass);
        DrawCircleV(center, radius * 0.5f, brassDark);
    }

    // Small value window (black, framed) like the counters set into old instrument faces.
    void drawReadoutWindow(Vector2 center, const char* text, float size, Color color) {
        const float width = textWidth(text, size) + size * 0.8f;
        const float height = size + 6;
        const Rectangle box{center.x - width / 2, center.y - height / 2, width, height};
        DrawRectangleRec({box.x - 1, box.y - 1, box.width + 2, box.height + 2}, brassDark);
        DrawRectangleRec(box, {6, 6, 5, 255});
        drawText(text, center.x, box.y + 3, size, color, Align::center);
    }

    void drawGauge(Vector2 center, float radius, const char* title, const char* unit, const Dial& dial, float needle,
                   const std::string& value) {
        drawBezel(center, radius);
        drawDial(center, radius, dial, 10);
        drawText(unit, center.x, center.y - radius * 0.36f - 5, 10, dialInk, Align::center);
        drawEngraved(title, center.x, center.y + radius + 16, 20, cream, Align::center);   // name plate below the bezel
        drawReadoutWindow({center.x, center.y + radius * 0.6f}, value.c_str(), 10, cream);
        drawNeedle(center, radius * 0.8f, dialAngle(needle, dial.minimum, dial.maximum), 3, dialInk);
        drawHub(center, radius * 0.1f);
        drawGlass(center, radius);
    }

    void drawTachometer(Vector2 center, float radius, const EngineGaugeRanges& ranges, float crankRpm, float crankNeedle) {
        const Dial dial{.minimum = 0, .maximum = ranges.tachometerMaximum_rpm, .majorStep = ranges.tachometerStep_rpm,
                        .minorDivisions = 5, .labelDivisor = 100, .greenFrom = ranges.tachometerGreenFrom_rpm,
                        .greenTo = ranges.tachometerGreenTo_rpm, .redFrom = ranges.tachometerRedFrom_rpm};
        drawBezel(center, radius);
        drawDial(center, radius, dial, 20);
        drawText("R.P.M. x100", center.x, center.y - radius * 0.36f, 10, dialInk, Align::center);
        drawText("ENGINE", center.x, center.y + radius * 0.2f, 10, dialInk, Align::center);
        drawReadoutWindow({center.x, center.y + radius * 0.48f}, format("%4.0f", wholeForDisplay(crankRpm)), 20, cream);
        drawNeedle(center, radius * 0.84f, dialAngle(crankNeedle, dial.minimum, dial.maximum), 4, dialInk);
        drawHub(center, radius * 0.08f);
        drawGlass(center, radius);
    }

    // ---- Lever quadrant ----

    void drawLever(Rectangle slot, float value, Color knobColor, const char* title, const char* topLabel,
                   const char* bottomLabel, const std::string& readout) {
        const float cx = slot.x + slot.width / 2;
        const float bottom = slot.y + slot.height;
        drawEngraved(title, cx, slot.y - 44, 20, cream, Align::center);
        drawEngraved(topLabel, cx, slot.y - 18, 10, dimCream, Align::center);
        drawEngraved(bottomLabel, cx, bottom + 8, 10, dimCream, Align::center);
        for (int tick = 0; tick <= 10; ++tick) {
            const float y = slot.y + slot.height * float(tick) / 10;
            const float length = tick % 5 == 0 ? 10.0f : 5.0f;
            DrawLineEx({cx - 12 - length, y}, {cx - 12, y}, 1.5f, dimCream);
            DrawLineEx({cx + 12, y}, {cx + 12 + length, y}, 1.5f, dimCream);
        }
        DrawRectangleRounded(slot, 1.0f, 6, engraving);
        DrawRectangleRounded({slot.x + 2, slot.y + 2, slot.width - 4, slot.height - 4}, 1.0f, 6, {4, 4, 3, 255});

        const float y = slot.y + slot.height * (1 - std::clamp(value, 0.0f, 1.0f));
        const Rectangle knob{cx - 26, y - 11, 52, 22};
        DrawRectangleRounded({knob.x + 3, knob.y + 4, knob.width, knob.height}, 0.5f, 6, Fade(BLACK, 0.5f));
        DrawRectangleRounded(knob, 0.5f, 6, knobColor);
        DrawRectangleRounded({knob.x + 2, knob.y + 1, knob.width - 4, 8}, 0.5f, 6, Fade(WHITE, 0.16f));
        for (int grip = -1; grip <= 1; ++grip) {
            DrawLineEx({cx + float(grip) * 9, knob.y + 6}, {cx + float(grip) * 9, knob.y + knob.height - 5}, 2,
                       Fade(BLACK, 0.4f));
        }
        drawReadoutWindow({cx, bottom + 36}, readout.c_str(), 20, cream);
    }

    // ---- Strip chart recorder ----
    constexpr Color blueInk{25, 60, 109, 255}, redInk{166, 42, 33, 255};
    constexpr Color greenInk{17, 103, 77, 255}, violetInk{100, 54, 127, 255};
    constexpr Color paper{249, 240, 212, 255}, rule{188, 120, 103, 255};

    struct Series {
        std::vector<Vector2> values;   // seconds from the left edge, reading
        Color color;
        const char* label;
    };

    void drawPen(Vector2 pivot, Vector2 tip, Color ink) {
        const Vector2 collar{tip.x + 0.26f * (pivot.x - tip.x), tip.y + 0.26f * (pivot.y - tip.y)};
        DrawLineEx({pivot.x + 2, pivot.y + 3}, {tip.x + 2, tip.y + 3}, 7, Fade(BLACK, 0.18f));
        DrawLineEx(pivot, tip, 3, {50, 45, 37, 255});
        DrawLineEx(pivot, collar, 7, {61, 58, 52, 255});
        DrawLineEx(pivot, collar, 5, {175, 169, 148, 255});
        DrawLineEx({pivot.x, pivot.y - 1}, {collar.x, collar.y - 1}, 1, WHITE);
        DrawCircleV(collar, 4, ink);
        DrawCircleV(tip, 2.8f, ink);
        DrawCircleV(pivot, 7, {26, 25, 23, 255});
        drawScrew(pivot, 5);
    }

    void drawChart(Rectangle area, const char* title, double now, float minimum, float maximum,
                   const std::vector<const Series*>& channels, double duration = historyWindow_s) {
        const float left = area.x + 200, right = area.x + area.width - 90;
        const float top = area.y + 15, bottom = area.y + area.height - 15;
        const float mid = (top + bottom) / 2;
        const double speed = (right - left) / duration;
        const double division = duration == historyWindow_s ? 5.0 : 0.01;
        float peak = maximum;
        for (auto channel : channels) {
            for (auto p : channel->values) {
                if (std::isfinite(p.y)) peak = std::max(peak, p.y);
            }
        }
        if (peak > maximum) maximum = minimum + niceCeiling((peak - minimum) * 1.05f);

        DrawRectangleRounded(area, 0.08f, 6, {32, 31, 28, 255});
        const Rectangle sheet{left - 40, area.y + 3, right - left + 106, area.height - 6};
        DrawRectangleRec(sheet, paper);
        DrawRectangleGradientV(int(sheet.x), int(sheet.y), int(sheet.width), 7, Fade(BLACK, .24f), Fade(BLACK, 0));
        DrawRectangleGradientV(int(sheet.x), int(sheet.y + sheet.height - 7), int(sheet.width), 7, Fade(BLACK, 0), Fade(BLACK, .24f));
        const Color fine{228, 198, 171, 255};
        for (int i = 0; i <= 8; ++i) {
            const float y = top + (bottom - top) * i / 8;
            DrawLineV({left, y}, {right + 65, y}, i % 4 ? fine : rule);
        }
        // The tractor holes and rulings travel with the ink, including across time rollovers.
        const double minor = division / 10;
        const double phase = std::fmod(now, division);
        for (int i = -10; i <= int(duration / minor) + 1; ++i) {
            const float x = right - float((phase + i * minor) * speed);
            if (x < left || x > right + 65) continue;
            DrawLineV({x, top}, {x, bottom}, i % 10 ? fine : rule);
            if (i % 2 == 0) {
                for (float y : {top - 6, bottom + 6}) {
                    DrawCircleV({x, y + 1}, 2.4f, WHITE);
                    DrawCircleV({x, y}, 2.2f, {72, 63, 49, 255});
                }
            }
        }
        for (float t : {0.f, .5f, 1.f}) {
            const float value = maximum + (minimum - maximum) * t;
            drawText(format(maximum - minimum < 10 ? "%.2f" : "%.0f", value),
                     left - 4, top + (bottom - top) * t - 5, 10, blueInk, Align::right);
        }

        drawText(title, area.x + 12, area.y + 10, 12, cream);
        drawText(division == 5 ? "5 S / DIV" : "10 MS / DIV", area.x + 12, area.y + area.height - 18, 10, dimCream);
        const float spacing = std::min(17.f, (area.height - 46) / float(channels.size()));
        for (std::size_t i = 0; i < channels.size(); ++i) {
            const auto& channel = *channels[i];
            const float row = mid + (float(i) - (float(channels.size()) - 1) / 2) * spacing;
            DrawRectangleRec({area.x + 11, row - 5, 12, 10}, paper);
            DrawLineEx({area.x + 12, row}, {area.x + 22, row}, 3, channel.color);
            drawText(channel.label, area.x + 29, row - 5, 10, cream);
            if (channel.values.empty()) continue;
            const float last = channel.values.back().y;
            drawText(format(std::abs(last) < 10 ? "%.2f" : "%.1f", last), left - 49, row - 5, 10, cream, Align::right);

            Vector2 previous{};
            bool connected = false;
            for (auto p : channel.values) {
                if (!std::isfinite(p.y)) {
                    connected = false;
                    continue;
                }
                const float fraction = std::clamp((p.y - minimum) / (maximum - minimum), 0.f, 1.f);
                const Vector2 point{left + float(p.x * speed), bottom - fraction * (bottom - top)};
                if (connected) DrawLineEx(previous, point, 1.65f, channel.color);
                previous = point;
                connected = true;
            }
            if (connected) drawPen({right + 77, row}, previous, channel.color);
        }
    }

    void drawExhaustStrip(Rectangle area, const EngineDashboardData& data) {
        constexpr double duration = 0.05;
        const auto& wave = data.exhaustPressureWave_kPa;
        const double dt = data.exhaustPressureSamplePeriod_s;
        Series trace{{}, blueInk, "PIPE KPA"};
        float low = 100, high = 101;
        if (!wave.empty() && dt > 0) {
            // Keep both extrema in chronological order per pixel, and always end on the newest sample.
            const auto stride = std::max<std::size_t>(1, std::size_t(duration / (dt * std::max(1.f, area.width - 290))));
            const auto append = [&](std::size_t index) {
                trace.values.push_back({float(duration - (wave.size() - 1 - index) * dt), wave[index]});
            };
            const auto count = std::min(wave.size(), std::size_t(duration / dt) + 1);
            const auto start = wave.size() - count;
            for (auto i = start; i < wave.size(); i += stride) {
                auto [a, b] = std::minmax_element(wave.begin() + i, wave.begin() + std::min(wave.size(), i + stride));
                if (a > b) std::swap(a, b);
                append(a - wave.begin());
                if (b != a) append(b - wave.begin());
            }
            if (trace.values.back().x < float(duration)) append(wave.size() - 1);
            const auto [a, b] = std::minmax_element(wave.begin() + start, wave.end());
            const float span = std::max(0.5f, *b - *a);
            low = (*a + *b) / 2 - span * .55f;
            high = low + span * 1.1f;
        }
        drawChart(area, "EXHAUST", data.simulatedTime_s, low, high, {&trace}, duration);
    }

    void drawEngineBlock(Rectangle area, const std::optional<EngineBlockPose<float>>& pose) {
        const Rectangle screen = area;
        DrawRectangleRec(screen, {32, 31, 28, 255});
        drawText("BLOCK  /  MAGNIFIED", screen.x + 8, screen.y + 6, 10, cream);
        if (pose) {
            const auto& [x, y, z] = pose->position_m;
            const auto& [roll, pitch, yaw] = pose->orientation_rad;
            const Vector2 center{screen.x + screen.width * 0.5f, screen.y + (screen.height - 4) / 2};
            const float size = (screen.height - 36) * 0.28f;
            const auto project = [](Vector3 point) {
                return Vector2{point.y + 0.65f * point.x, -point.z - 0.32f * point.x};
            };
            const Vector2 translation = project({x, y, z});
            const Vector3 rotation{roll, pitch, yaw};
            const float angle = Vector3Length(rotation);
            const auto wireframe = [&](bool moving, Color color) {
                std::array<Vector2, 8> corners;
                for (std::size_t corner = 0; corner < corners.size(); ++corner) {
                    Vector3 point{corner & 1 ? 1.0f : -1.0f, corner & 2 ? 0.85f : -0.85f,
                                  corner & 4 ? 0.55f : -0.55f};
                    if (moving && angle > 0) {
                        point = Vector3RotateByAxisAngle(point, rotation, std::min(12 * angle, 0.55f));
                    }
                    const Vector2 projected = project(point);
                    corners[corner] = {
                        center.x + size * (projected.x + (moving ? std::tanh(600 * translation.x) : 0)),
                        center.y + size * (projected.y + (moving ? 0.48f * std::tanh(600 * translation.y) : 0))};
                }
                for (std::size_t corner = 0; corner < corners.size(); ++corner) {
                    for (const std::size_t edge : {1u, 2u, 4u}) {
                        if (!(corner & edge)) {
                            DrawLineV(corners[corner], corners[corner | edge], color);
                        }
                    }
                }
            };
            BeginScissorMode(int(screen.x), int(screen.y + 17), int(screen.width), int(screen.height - 19));
            wireframe(false, GRAY);
            wireframe(true, lampAmber);
            EndScissorMode();
            drawText(format("RPY DEG %+.2f %+.2f %+.2f", RAD2DEG * roll, RAD2DEG * pitch, RAD2DEG * yaw),
                     screen.x + 8, screen.y + screen.height - 16, 10, cream);
        }
    }

    // ---- Header and footer ----

    // Mechanical drum counter: the last (tenths) drum is painted the other way round. Returns its left edge.
    float drawCounter(float right, float centerY, double time_s) {
        constexpr int drums = 7;
        constexpr float cellWidth = 16;
        constexpr float cellHeight = 24;
        const long long tenths = std::llround(std::max(0.0, time_s) * 10) % 10'000'000;
        char digits[16];
        std::snprintf(digits, sizeof(digits), "%07lld", tenths);
        drawEngraved("SEC", right, centerY - 5, 10, dimCream, Align::right);
        const float x = right - textWidth("SEC", 10) - 10 - drums * cellWidth;
        const float y = centerY - cellHeight / 2;
        DrawRectangleRec({x - 3, y - 3, drums * cellWidth + 6, cellHeight + 6}, brassDark);
        for (int drum = 0; drum < drums; ++drum) {
            const bool fraction = drum == drums - 1;
            const Rectangle cell{x + float(drum) * cellWidth + 1, y, cellWidth - 2, cellHeight};
            DrawRectangleRec(cell, fraction ? cream : Color{12, 12, 11, 255});
            const char digit[2] = {digits[drum], 0};
            drawText(digit, cell.x + cell.width / 2, cell.y + 2, 20, fraction ? engraving : cream, Align::center);
            DrawRectangleGradientV(int(cell.x), int(cell.y), int(cell.width), int(cellHeight / 2), Fade(BLACK, 0.55f),
                                   Fade(BLACK, 0));
            DrawRectangleGradientV(int(cell.x), int(cell.y + cellHeight / 2), int(cell.width), int(cellHeight / 2),
                                   Fade(BLACK, 0), Fade(BLACK, 0.55f));
        }
        drawEngraved("SIM TIME", x - 10, centerY - 5, 10, dimCream, Align::right);
        return x - 10 - textWidth("SIM TIME", 10);
    }

    // Text at size 20 when it fits, otherwise at the native size 10, cut short with '~' if even that is too wide.
    void drawFitted(const char* text, float x, float y, float maximumWidth, Color color, Align align) {
        const float size = textWidth(text, 20) <= maximumWidth ? 20.0f : 10.0f;
        std::string fitted = text;
        if (textWidth(text, size) > maximumWidth) {
            while (fitted.size() > 1 && textWidth((fitted + "~").c_str(), size) > maximumWidth) {
                fitted.pop_back();
            }
            fitted += '~';
        }
        drawText(fitted.c_str(), x, y - size / 2, size, color, align);
    }

    // ---- Layout, shared by drawing and mouse input ----

    struct Layout {
        Rectangle header;
        Rectangle footer;
        Rectangle tachPlate;
        Rectangle quadrantPlate;
        Rectangle switchPlate;
        Rectangle gaugePlate;
        Rectangle drivePlate;                  // under the gauges: slow cranking and the supercharger
        Vector2 slowCrankLamp;
        Vector2 superchargerLamp;
        Vector2 superchargerGearLamp;
        Vector2 superchargerSlipLamp;
        std::array<Rectangle, 3> leverSlots;   // throttle, mixture, coolant
        std::vector<Vector2> magnetoSwitches;
        float magnetoSwitchWidth;
        Vector2 starterButton;
        Vector2 pauseLamp;
        Rectangle gearWindow;                  // propeller gear ratio readout in the tachometer plate corner
        Rectangle fuelGauge;                   // fuel reserve sight glass in the opposite corner
        Vector2 lowFuelLamp;
        Vector2 overspeedLamp;                 // below the LOW FUEL lamp
        Rectangle nameplate;                   // engine name plate with the engine selector arrows
        Rectangle previousEngineButton;
        Rectangle nextEngineButton;
        std::array<Rectangle, 9> dialogButtons{}; // workshop menus, inspector, Electric and Plots
        Rectangle pitchPlate, governorSwitch;
        std::array<Rectangle, 4> pushButtons;   // RPM -/+, pitch -/+
    };

    Layout computeLayout(std::size_t magnetoCount, bool hasCoolingSystem) {
        const float width = float(GetScreenWidth());
        const float height = float(GetScreenHeight());
        Layout layout;
        layout.header = {margin, margin, width - 2 * margin, headerHeight};
        layout.footer = {margin, height - margin - footerHeight, width - 2 * margin, footerHeight};
        const float top = layout.header.y + headerHeight + margin;
        const float bodyHeight = layout.footer.y - margin - top;
        const float tachHeight = std::min(300.0f, bodyHeight * 0.42f);
        layout.tachPlate = {margin, top, leftColumnWidth, tachHeight};
        layout.switchPlate = {margin, top + bodyHeight - switchPlateHeight, leftColumnWidth, switchPlateHeight};
        const float quadrantTop = top + tachHeight + margin;
        layout.quadrantPlate = {margin, quadrantTop, leftColumnWidth, layout.switchPlate.y - margin - quadrantTop};
        const float gaugeX = 2 * margin + leftColumnWidth;
        layout.gaugePlate = {gaugeX, top, width - margin - gaugeX, bodyHeight - drivePlateHeight - margin};
        layout.drivePlate = {gaugeX, top + bodyHeight - drivePlateHeight, layout.gaugePlate.width, drivePlateHeight};
        const float driveMiddle = layout.drivePlate.y + drivePlateHeight / 2;
        layout.slowCrankLamp = {gaugeX + 24, driveMiddle};
        layout.superchargerLamp = {gaugeX + 170, driveMiddle};
        layout.superchargerGearLamp = {gaugeX + 316, driveMiddle};
        layout.superchargerSlipLamp = {gaugeX + 462, driveMiddle};

        const Rectangle& quadrant = layout.quadrantPlate;
        const std::size_t leverCount = hasCoolingSystem ? 3 : 2;
        for (std::size_t lever = 0; lever < leverCount; ++lever) {
            const float cx = quadrant.x + quadrant.width * (float(lever) + 0.5f) / float(leverCount);
            layout.leverSlots[lever] = {cx - 6, quadrant.y + 58, 12, std::max(20.0f, quadrant.height - 58 - 105)};
        }

        const Rectangle& switches = layout.switchPlate;
        const float switchLeft = switches.x + 50;
        const float switchRight = switches.x + switches.width - 14;
        layout.magnetoSwitchWidth = (switchRight - switchLeft) / float(std::max<std::size_t>(magnetoCount, 1));
        for (std::size_t magneto = 0; magneto < magnetoCount; ++magneto) {
            layout.magnetoSwitches.push_back(
                {switchLeft + layout.magnetoSwitchWidth * (float(magneto) + 0.5f), switches.y + 44});
        }
        const float bottomRow = switches.y + switches.height - 24;
        layout.starterButton = {switches.x + 52, bottomRow};
        layout.pauseLamp = {switches.x + 300, bottomRow};

        // Bottom right corner of the tachometer plate, clear of the round dial
        const Rectangle& tach = layout.tachPlate;
        layout.gearWindow = {tach.x + tach.width - 92, tach.y + tach.height - 34, 76, 20};
        layout.fuelGauge = {tach.x + 14, layout.gearWindow.y, 78, 20};
        layout.lowFuelLamp = {tach.x + 22, tach.y + 22};
        layout.overspeedLamp = {tach.x + 22, tach.y + 46};

        const Rectangle& header = layout.header;
        constexpr float rowHeight = 28;
        layout.nameplate = {header.x + 20, header.y + 6, 340, rowHeight};
        const float plateMiddle = layout.nameplate.y + layout.nameplate.height / 2;
        layout.previousEngineButton = {layout.nameplate.x + 16, plateMiddle - 8, 18, 16};
        layout.nextEngineButton = {layout.nameplate.x + layout.nameplate.width - 34, plateMiddle - 8, 18, 16};
        const float rowY = layout.nameplate.y + rowHeight + 4;
        constexpr float dialogButtonWidth = 70;
        for (std::size_t button = 0, slot = 0; button < layout.dialogButtons.size(); ++button) {
            if (button == editorDialog) continue;
#ifdef ENGINE_VULKAN_VIEW
            if (isWorkshopButton(button)) continue;
#endif
            layout.dialogButtons[button] = {layout.nameplate.x + float(slot++) * (dialogButtonWidth + 6), rowY + 2,
                                            dialogButtonWidth, rowHeight - 4};
        }
        const float y = quadrant.y + quadrant.height - 52;
        layout.pitchPlate = {quadrant.x + 10, y, 360, 44};
        layout.governorSwitch = {quadrant.x + 18, y + 6, 70, 32};
        for (int i = 0; i < 4; ++i)
            layout.pushButtons[i] = {quadrant.x + 94 + 141 * (i / 2) + 99 * (i % 2), y + 7, 30, 30};
        return layout;
    }

    // Brass push button with an engraved arrow pointing left or right; sinks while pressed.
    void drawSideArrowButton(Rectangle area, bool right, bool pressed) {
        DrawRectangleRec({area.x + 1, area.y + 2, area.width, area.height}, Fade(BLACK, 0.45f));
        DrawRectangleRec(area, pressed ? brassDark : brassLight);
        DrawRectangleLinesEx(area, 1, brassDark);
        const float cx = area.x + area.width / 2;
        const float cy = area.y + area.height / 2 + (pressed ? 1.0f : 0.0f);
        // raylib fills counter-clockwise triangles only
        if (right) {
            DrawTriangle({cx + 4, cy}, {cx - 3, cy - 5}, {cx - 3, cy + 5}, engraving);
        } else {
            DrawTriangle({cx - 4, cy}, {cx + 3, cy + 5}, {cx + 3, cy - 5}, engraving);
        }
    }

    bool isPressedOver(Rectangle area) {
        return IsMouseButtonDown(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(GetMousePosition(), area);
    }

    // A toggle and its engraved label to the right, clicked as one switch.
    Rectangle labelledLampHitArea(Vector2 lamp) {
        return {lamp.x - 11, lamp.y - 11, 128, 22};
    }

    Rectangle leverHitArea(const Rectangle& slot) {
        return {slot.x - 30, slot.y - 14, slot.width + 60, slot.height + 28};
    }

    void drawPitchButton(Rectangle rect, bool plus, bool enabled) {
        const bool down = enabled && isPressedOver(rect);
        Vector2 c{rect.x + 15, rect.y + 15};
        DrawCircleV(c, 15, brassDark);
        DrawCircleV(c, 14, plateHighlight);
        DrawCircleV(c, 13, engraving);
        c.y += down ? 1.f : -1.f;
        DrawCircleV(c, 11, down ? plateShadow : plateHighlight);
        DrawCircleV({c.x, c.y + 1}, 10, enabled ? Color{52, 55, 55, 255} : plateShadow);
        const auto ink = enabled ? cream : plateColor;
        DrawRectangleRec({c.x - 5, c.y, 10, 2}, ink);
        if (plus) DrawRectangleRec({c.x - 1, c.y - 4, 2, 10}, ink);
    }

    /*
        Fuel reserve: a sight glass showing the tank level against quarter marks (E, 1/2, F), the remaining mass,
        and a LOW FUEL lamp below lowFuelFraction of the capacity.
    */
    void drawFuelGauge(const Layout& layout, float reserve_kg, float capacity_kg) {
        constexpr float lowFuelFraction = 0.1f;
        const Rectangle& glass = layout.fuelGauge;
        drawEngraved("FUEL RESERVE", glass.x - 2, glass.y - 14, 10, cream);
        DrawRectangleRec({glass.x - 1, glass.y - 1, glass.width + 2, glass.height + 2}, brassDark);
        DrawRectangleRec(glass, {6, 6, 5, 255});
        const bool known = capacity_kg > 0 && std::isfinite(reserve_kg);
        const float level = known ? std::clamp(reserve_kg / capacity_kg, 0.0f, 1.0f) : 0.0f;
        const bool low = known && level < lowFuelFraction;
        DrawRectangleRec({glass.x, glass.y, glass.width * level, glass.height}, Fade(low ? lampRed : lampAmber, 0.55f));
        for (int mark = 1; mark < 4; ++mark) {
            const float x = glass.x + glass.width * float(mark) / 4;
            DrawLineEx({x, glass.y}, {x, glass.y + (mark == 2 ? 7.0f : 4.0f)}, 1, cream);
        }
        drawText("E", glass.x - 8, glass.y + 5, 10, dimCream, Align::center);
        drawText("F", glass.x + glass.width + 7, glass.y + 5, 10, dimCream, Align::center);
        drawText(known ? format("%.1f KG", reserve_kg) : "N/A", glass.x + glass.width / 2, glass.y + 6, 10, cream,
                 Align::center);
        drawLamp(layout.lowFuelLamp, lampRadius, lampRed, low);
        drawEngraved("LOW FUEL", layout.lowFuelLamp.x + 14, layout.lowFuelLamp.y - 5, 10, cream);
    }

    /*
        Inertia starter beside its button: the flywheel speed as a bar (amber while the motor winds it, green while
        the jaw cranks the engine, red while the slip clutch slips) and in thousands of rpm.
    */
    void drawInertiaStarter(Vector2 button, const InertiaStarterReading& starter) {
        const char* state = starter.meshed ? "STARTER  MESHED" : starter.winding ? "STARTER  WINDING"
                          : starter.flywheelRPM > 50 ? "STARTER  COASTING" : "STARTER";
        drawEngraved(state, button.x + 26, button.y - 14, 10, cream);
        const Rectangle bar{button.x + 26, button.y + 1, 68, 7};
        DrawRectangleRec({bar.x - 1, bar.y - 1, bar.width + 2, bar.height + 2}, brassDark);
        DrawRectangleRec(bar, {6, 6, 5, 255});
        const Color fill = starter.slipping ? lampRed : starter.meshed ? lampGreen : lampAmber;
        DrawRectangleRec({bar.x, bar.y, bar.width * std::clamp(starter.flywheelFraction, 0.0f, 1.0f), bar.height},
                         Fade(fill, 0.75f));
        drawText(format("%4.1fK", starter.flywheelRPM / 1000), bar.x + bar.width + 4, bar.y - 1, 10, cream);
    }

    Rectangle magnetoHitArea(const Layout& layout, std::size_t magneto) {
        const Vector2 base = layout.magnetoSwitches[magneto];
        return {base.x - layout.magnetoSwitchWidth / 2, base.y - 22, layout.magnetoSwitchWidth, 44};
    }

#ifndef ENGINE_VULKAN_VIEW
    void loadTextures() {
        Image crackle = GenImageCellular(256, 256, 12);
        crackleTexture = LoadTextureFromImage(crackle);
        UnloadImage(crackle);
        Image grain = GenImageWhiteNoise(256, 256, 0.5f);
        grainTexture = LoadTextureFromImage(grain);
        UnloadImage(grain);
        for (const auto& texture : {crackleTexture, grainTexture}) {
            SetTextureWrap(texture, TEXTURE_WRAP_REPEAT);
        }
    }
#endif
}

#ifndef ENGINE_VULKAN_VIEW
GUI::GUI(int width, int height, const char* title) {
    if (windowOpen) {
        throw std::logic_error("Only one GUI window can be open at a time");
    }
#ifdef ENGINE_CHECK_OPENGL
    // raylib 5.5 enters rlgl even when GLFW initialization failed. Probe
    // the same context first so an unsupported driver gives a useful error.
    if (!glfwInit()) throw std::runtime_error("Cannot connect to the display. Start the dashboard in a graphical session.");
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif
    auto* probe = glfwCreateWindow(16, 16, title, nullptr, nullptr);
    if (!probe) {
        glfwTerminate();
        throw std::runtime_error("The dashboard requires an OpenGL 3.3 core graphics driver.");
    }
    glfwDestroyWindow(probe);
    glfwDefaultWindowHints();
#endif
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT);
    SetTraceLogLevel(LOG_WARNING);
    InitWindow(width, height, title);
    if (!IsWindowReady()) {
        throw std::runtime_error("Could not open the GUI window");
    }
    SetWindowMinSize(1100, 720);
    SetTargetFPS(60);
    loadTextures();
    windowOpen = true;
}

GUI::~GUI() {
    UnloadTexture(crackleTexture);
    UnloadTexture(grainTexture);
    CloseWindow();
    windowOpen = false;
}

bool GUI::isOpen() const {
    return !WindowShouldClose();
}
#endif

void GUI::setEditorOpen(bool open) {
    auto& editor = dialogs[std::size_t(Dialog::editor)];
    if (editor.open == open) return;
    editor.open = open;
    std::erase(dialogOrder, Dialog::editor);
    if (open) dialogOrder.push_back(Dialog::editor);
}

void GUI::cancelInteraction() {
    draggedLever = draggedDialog = activeDialog = activeControl = -1;
    schematicDragged.reset();
    schematicPanning = false;
    lastCardClick.reset();
    schematicRenamed.reset();
    SetExitKey(KEY_ESCAPE);
}

namespace {
    // ---- Floating configuration dialogs of the 3D view ----

    constexpr float dialogWidth = 340;
    constexpr float dialogTitleHeight = 24;
    constexpr float dialogRowHeight = 28;
    constexpr float dialogSliderLeft = 122;            // from the dialog's left edge
    constexpr float dialogValueWidth = 86;             // right of the slider slot

    constexpr std::array<const char*, 8> dialogTitles{"CAMERA", "SMOKE RAKE", "ENGINEER", "FLOW OBSTACLE",
                                                      "ENGINE AUDIO", "ATMOSPHERE", "ENGINE EDITOR", "PLANET / WORKSHOP"};
    constexpr std::array<const char*, 6> dialogCaptions{"CAMERA", "SMOKE", "AVATAR", "OBSTACLE", "AUDIO", "AIR"};

    constexpr std::size_t plotsButton = 8;
    constexpr Rectangle startTest{122, 52, 126, 26}, openProfiles{256, 52, 110, 26};
    constexpr Rectangle olderTest{122, 52, 86, 26}, newerTest{216, 52, 86, 26};
    constexpr Rectangle axisTest{40, 94, 182, 27};
    Rectangle deleteTest(float w) { return {w-134, 52, 100, 26}; }
    Rectangle testSlice(float w, int direction) { return {w/2 + direction*221 - 18, 94, 36, 27}; }
    Rectangle confirmTest(float w, float h, bool yes) { return {w/2 + (yes ? 16.f : -148.f), h/2+12, 132, 32}; }
    using TestSlice = std::pair<float, int>;
    std::vector<TestSlice> testSlices(const performance::Profile& p, bool pressureAxis) {
        std::vector<TestSlice> result;
        for (const auto& v : p.points) {
            TestSlice key{pressureAxis ? v.throttle : v.pressure, v.boost};
            if (std::ranges::find(result, key) == result.end()) result.push_back(key);
        }
        return result;
    }
    constexpr float plotScreenGap = 6;
    constexpr int plotScreenCount = 6;

    struct DialogControl {
        // A readout only shows its text: amber when its value is not 0, dim below 0.
        enum class Kind { slider, toggle, button, cycle, readout };
        Kind kind;
        const char* label;
        std::string text;                              // value, lamp state, button caption or the cycled choice
        float value = 0;                               // the slider's; a toggle is on when not 0
        float minimum = 0;
        float maximum = 1;
        // A slider's new value, a cycle's step (+1 / -1); toggles and buttons ignore it.
        std::function<void(view_settings::Settings&, EngineControlInput&, float)> set;
        float wheelStep = 0; // zero uses the default 2% of the slider range
    };

    using DialogKind = DialogControl::Kind;
    using view_settings::Settings;

    float wrapAngle_deg(float angle_deg) {
        return angle_deg - 360.0f * std::round(angle_deg / 360.0f);
    }

    DialogControl angleSlider(const char* label, float angle_rad, float limit_deg) {
        const float angle_deg = wrapAngle_deg(angle_rad * RAD2DEG);
        return {DialogKind::slider, label, format("%+.0f DEG", wholeForDisplay(angle_deg)), angle_deg, -limit_deg,
                limit_deg, {}};
    }

    DialogControl lengthSlider(const char* label, float value_m, const std::array<float, 2>& range) {
        return {DialogKind::slider, label, format("%+.2f M", value_m), value_m, range[0], range[1], {}};
    }

    std::vector<DialogControl> electricsControls(const std::optional<ElectricsReading>& electrics) {
        std::vector<DialogControl> controls;
        const auto readout = [&](const char* label, std::string text, float state = 0) {
            controls.push_back({DialogKind::readout, label, std::move(text), state, 0, 1, {}});
        };
        const auto toggle = [&](const char* label, bool on, bool EngineControlInput::* flag) {
            controls.push_back({DialogKind::toggle, label, on ? "ON" : "OFF", on ? 1.0f : 0.0f, 0, 1,
                                [flag](Settings&, EngineControlInput& input, float) { input.*flag = true; }});
        };
        if (!electrics) {
            readout("", "NO ELECTRICAL SYSTEM", -1);
            return controls;
        }
        const auto& e = *electrics;
        toggle("BATTERY MASTER", e.batteryMaster, &EngineControlInput::toggleBatteryMaster);
        toggle("GROUND POWER", e.groundPower, &EngineControlInput::toggleGroundPower);
        if (e.hasGenerator) {
            toggle("GEN FIELD", e.generatorField, &EngineControlInput::toggleGeneratorField);
        }
        // Amber when the bus sags 15 % below its nominal voltage
        readout("BUS", format("%.1f V  (%.0f V NOM)", e.busVoltage_V, e.nominalVoltage_V),
                e.busVoltage_V < 0.85f * e.nominalVoltage_V ? 1.0f : 0.0f);
        const float batteryCurrent = std::abs(e.batteryCurrent_A) < 0.05f ? 0.0f : e.batteryCurrent_A;
        readout("BATTERY",
                format("%.0f %%  %s %.1f A", e.batteryCharge * 100,
                       batteryCurrent > 0 ? "DISCHG" : batteryCurrent < 0 ? "CHARGE" : "IDLE", std::abs(batteryCurrent)),
                e.batteryCharge < 0.3f ? 1.0f : 0.0f);
        if (e.hasGenerator) {
            readout("GENERATOR",
                    format("%.0f RPM  %.1f A  %s", e.generatorRPM, e.generatorCurrent_A,
                           e.currentLimited ? "LIMIT" : e.generatorOnline ? "ONLINE" : "CUT-OUT"),
                    e.currentLimited ? 1.0f : e.generatorOnline ? 0.0f : -1.0f);
        }
        for (std::size_t index = 0; index < e.devices.size(); ++index) {
            const auto& device = e.devices[index];
            std::string text = device.energised ? format("%.1f V  %+.1f A", device.voltage_V, device.current_A) : "DEAD";
            if (device.motorSpeed >= 0) {
                text += format("  %.0f %%", device.motorSpeed * 100);
            }
            if (device.switchable) {
                // The load's switch: its lamp shows the switch, the text what the load gets
                controls.push_back({DialogKind::toggle, device.name.c_str(),
                                    device.switchedOn ? text : std::string("OFF"), device.switchedOn ? 1.0f : 0.0f, 0,
                                    1, [index](Settings&, EngineControlInput& input, float) {
                                        input.toggleElectricDevice = index;
                                    }});
            } else {
                readout(device.name.c_str(), std::move(text), device.energised ? 0.0f : -1.0f);
            }
        }
        return controls;
    }

    std::vector<DialogControl> breakerControls(const std::optional<ElectricsReading>& electrics) {
        auto controls = electricsControls(electrics);
        std::stable_partition(controls.begin(), controls.end(),
                              [](const DialogControl& item) { return item.kind == DialogKind::toggle; });
        return controls;
    }

    constexpr std::size_t breakerColumns = 3;
    constexpr float breakerTop = 150, breakerRowHeight = 76;
    Rectangle breakerTile(std::size_t cell, float width) {
        const float columnWidth = (width - 64) / breakerColumns;
        return {32 + columnWidth * float(cell % breakerColumns), breakerTop + breakerRowHeight * float(cell / breakerColumns),
                columnWidth - 12, breakerRowHeight - 10};
    }
#ifdef ENGINE_VULKAN_VIEW
    constexpr float supplyHeight = 144;
    using Supply = EngineControlInput::SupplyControl;
    constexpr std::array supplyControls{Supply::lamp, Supply::tap, Supply::diode, Supply::regulator};
    constexpr std::array supplyLabels{"CEILING LAMP", "TRANSFORMER TAP", "DIODE DROP", "REGULATOR"};
    Rectangle supplyTile(std::size_t index) {
        const float pitch = (GetScreenWidth() - 64.f) / supplyControls.size();
        return {32 + pitch * float(index), GetScreenHeight() - supplyHeight + 8, pitch - 12, 72};
    }
    Rectangle supplyArrow(Rectangle tile, bool increase) {
        return {tile.x + (increase ? tile.width - 42 : 8), tile.y + 30, 34, 32};
    }
#else
    constexpr float supplyHeight = 0;
#endif
    std::size_t breakerVisibleRows(float height) {
        return std::size_t(std::max(1.0f, std::floor((height - supplyHeight - breakerTop - 30) / breakerRowHeight)));
    }

    // The labels point into the reading, which must outlive the controls.
    std::vector<DialogControl> editorControls(const std::optional<EditorReading>& editor) {
        std::vector<DialogControl> controls;
        if (!editor) {
            controls.push_back({DialogKind::readout, "", "OPENING THE EDITOR", -1, 0, 1, {}});
            return controls;
        }
        controls.push_back({DialogKind::readout, "", editor->title, 1, 0, 1, {}});
        for (std::size_t i = 0; i < editor->rows.size(); ++i) {
            const auto& row = editor->rows[i];
            const auto step = [i](Settings&, EngineControlInput& input, float value) {
                input.editorStep = std::pair{i, value < 0 ? -1 : 1};
            };
            switch (row.kind) {
            case EditorRow::Kind::readout:
                controls.push_back({DialogKind::readout, row.label.c_str(), row.value, float(row.state), 0, 1, {}});
                break;
            case EditorRow::Kind::stepper:
                controls.push_back({DialogKind::cycle, row.label.c_str(), row.value, 0, 0, 1, step});
                break;
            case EditorRow::Kind::button:
                controls.push_back({DialogKind::button, row.label.c_str(), row.value, 0, 0, 1, step});
                break;
            }
        }
        return controls;
    }

    std::vector<DialogControl> dialogControls(std::size_t dialog, const Settings& settings,
                                              const view_settings::Ranges& ranges, const std::string& avatarName,
                                              const AudioReading& audio, Atmosphere air,
                                              const EngineDashboardData::WorldReading& world,
                                              const std::optional<EditorReading>& editor, bool choosingWorkshop,
                                              std::optional<world::LocalDateTime>& clockDraft) {
        if (dialog == atmosphereDialog) {
            return {
                {DialogKind::slider, "ISA ALTITUDE", format("%.0f M", air.pressureAltitude()),
                    air.pressureAltitude(), -500, 10000, [](Settings&, EngineControlInput& input, float v) {
                        input.atmosphere = Atmosphere::altitude(v);
                    }, 100},
                {DialogKind::slider, "PRESSURE", format("%.2f KPA", air.pressure_kPa), air.pressure_kPa, 26.4f, 108,
                    [air](Settings&, EngineControlInput& input, float v) { input.atmosphere = Atmosphere{v, air.temperature_C}; }, .5f},
                {DialogKind::slider, "TEMPERATURE", format("%.1f C", air.temperature_C), air.temperature_C, -55, 60,
                    [air](Settings&, EngineControlInput& input, float v) { input.atmosphere = Atmosphere{air.pressure_kPa, v}; }, 1},
                {DialogKind::readout, "DENSITY", format("%.3f KG/M3", air.density()), 0, 0, 1, {}},
                {DialogKind::button, "STANDARD AIR", "SEA LEVEL", 0, 0, 1,
                    [](Settings&, EngineControlInput& input, float) { input.atmosphere = Atmosphere{}; }}
            };
        }
        if (dialog == audioDialog) {
            std::vector<DialogControl> controls;
            const auto toggle = [&](const char* label, bool on, bool EngineControlInput::*member) {
                controls.push_back({DialogKind::toggle, label, on ? "ON" : "OFF", on ? 1.f : 0.f, 0, 1,
                    [member](Settings&, EngineControlInput& input, float) { input.*member = true; }});
            };
            controls.push_back({DialogKind::slider, "MASTER", format("%.0f %%", audio.volume * 100), audio.volume, 0, 1,
                [](Settings&, EngineControlInput& input, float value) { input.volumePosition = value; }});
            controls.push_back({DialogKind::slider, "AMBIENCE", format("%.0f %%", audio.ambience * 100), audio.ambience, 0, 1,
                [](Settings&, EngineControlInput& input, float value) { input.ambiencePosition = value; }});
            toggle("MUTE", audio.muted, &EngineControlInput::toggleMute);
            toggle("TIP VORTEX", audio.tipVortexSound, &EngineControlInput::toggleTipVortexSound);
            toggle("PROPWASH", audio.propwashSound, &EngineControlInput::togglePropwashSound);
            controls.push_back({DialogKind::cycle, "BUFFER", format("%.0f MS", audio.buffer_ms), 0, 0, 1,
                [](Settings&, EngineControlInput& input, float step) { input.audioBufferChange = int(step); }});
            controls.push_back({DialogKind::cycle, "SAMPLE RATE",
                format(audio.sampleRateReduced ? "AUTO %.3g KHZ" : "%.3g KHZ", audio.sampleRate_kHz),
                0, 0, 1, [](Settings&, EngineControlInput& input, float step) { input.audioSampleRateChange = int(step); }});
            controls.push_back({DialogKind::toggle, "RADIO SOURCE", audio.liveRadio ? "LIVE" : "SIMULATED",
                audio.liveRadio ? 1.f : 0.f, 0, 1, [](Settings&, EngineControlInput& input, float) {
                    input.toggleLiveRadio = true;
                }});
            if (audio.liveRadio) {
                const auto position = audio.radioLocation;
                controls.push_back({DialogKind::slider, "LATITUDE", format("%.2f", position.latitude),
                    float(position.latitude), -90, 90, [](Settings&, EngineControlInput& input, float value) {
                        input.radioLatitude = value;
                    }, .05f});
                controls.push_back({DialogKind::slider, "LONGITUDE", format("%.2f", position.longitude),
                    float(position.longitude), -180, 180, [](Settings&, EngineControlInput& input, float value) {
                        input.radioLongitude = value;
                    }, .05f});
            }
            if (!audio.available)
                controls.push_back({DialogKind::readout, "", "PLAYBACK UNAVAILABLE", -1, 0, 1, {}});
            return controls;
        }
        if (dialog == worldDialog) {
            const auto time=world.clock;
            static constexpr const char* months[]{"JAN","FEB","MAR","APR","MAY","JUN",
                                                  "JUL","AUG","SEP","OCT","NOV","DEC"};
            const auto stamp=[](const world::LocalDateTime& value) -> std::string {
                const auto date=value.date;
                return format("%02u %s %04d  %02d:%02d",unsigned(date.day()),months[unsigned(date.month())-1],
                              int(date.year()),value.minuteOfDay/60,value.minuteOfDay%60);
            };
            const std::string current=stamp(time)+(time.manual ? "  MANUAL" : "  LIVE");
            if (clockDraft) {
                const auto date=clockDraft->date;
                const unsigned month=unsigned(date.month()),day=unsigned(date.day());
                const auto lastDay=(date.year()/date.month()/std::chrono::last).day();
                const int hour=clockDraft->minuteOfDay/60, minute=clockDraft->minuteOfDay%60;
                const int offset=std::abs(time.offsetSeconds)/60;
                // Keep edits local until Apply so one date/time change
                // schedules only one refresh of the sky and billboards.
                return {
                    {DialogKind::readout, "LOCAL NOW", current, 1, 0, 1, {}},
                    {DialogKind::readout, "TIME ZONE", time.approximate ? "SOLAR ESTIMATE" :
                        format("UTC%c%02d:%02d",time.offsetSeconds<0 ? '-' : '+',offset/60,offset%60), 0, 0, 1, {}},
                    {DialogKind::slider, "MONTH", months[month-1], float(month), 1, 12,
                        [&clockDraft,date](Settings&, EngineControlInput&, float v) {
                            const auto target=date.year()/int(std::lround(v));
                            clockDraft->date=target/std::min(date.day(),(target/std::chrono::last).day());
                        }, 1},
                    {DialogKind::slider, "DAY", format("%02u",day), float(day), 1, float(unsigned(lastDay)),
                        [&clockDraft,date](Settings&, EngineControlInput&, float v) {
                            clockDraft->date=date.year()/date.month()/int(std::lround(v));
                        }, 1},
                    {DialogKind::slider, "HOUR (24H)", format("%02d",hour), float(hour), 0, 23,
                        [&clockDraft,minute](Settings&, EngineControlInput&, float v) {
                            clockDraft->minuteOfDay=int(std::lround(v))*60+minute;
                        }, 1},
                    {DialogKind::slider, "MINUTE", format("%02d",minute), float(minute), 0, 59,
                        [&clockDraft,hour](Settings&, EngineControlInput&, float v) {
                            clockDraft->minuteOfDay=hour*60+int(std::lround(v));
                        }, 1},
                    {DialogKind::button, "", "SET LOCAL TIME   "+stamp(*clockDraft), 0, 0, 1,
                        [&clockDraft](Settings&, EngineControlInput& input, float) {
                            input.localTime=clockDraft;
                            clockDraft.reset();
                        }},
                    {DialogKind::button, "", "RETURN TO REAL-WORLD TIME", 0, 0, 1,
                        [&clockDraft](Settings&, EngineControlInput& input, float) {
                            input.useRealTime=true;
                            clockDraft.reset();
                        }},
                    {DialogKind::button, "", "< BACK", 0, 0, 1,
                        [&clockDraft](Settings&, EngineControlInput&, float) { clockDraft.reset(); }}
                };
            }
            if (choosingWorkshop && !world.freeCamera) {
                std::vector<DialogControl> rows;
                for (std::size_t i=0;i<::world::workshopLocations.size();++i) {
                    const int delta=int(i)-int(world.locationIndex);
                    auto name=std::string(::world::workshopLocation(i).name);
                    if (!delta) name+="  (HOME)";
                    rows.push_back({DialogKind::button,"",std::move(name),0,0,1,
                        [delta](Settings&,EngineControlInput& input,float) {
                            input.workshopLocationChange=delta;
                            input.returnToWorkshop=!delta;
                        }});
                }
                rows.push_back({DialogKind::button,"","< BACK",0,0,1,
                    [](Settings&,EngineControlInput& input,float) { input.showWorkshops=true; }});
                return rows;
            }
            std::vector<DialogControl> rows{
                {DialogKind::button, "FLY TO", "SEARCH PLACES...", 0, 0, 1,
                    [](Settings&, EngineControlInput& input, float) { input.openPlaceSearch = true; }},
            };
            if(!world.freeCamera) rows.insert(rows.end(),{
                {DialogKind::button, "TELEPORT", "CHOOSE HANGAR...", 0, 0, 1,
                    [](Settings&, EngineControlInput& input, float) { input.showWorkshops = true; }},
                {DialogKind::readout, "LOCATION", world.location, 1, 0, 1, {}},
            });
            rows.insert(rows.end(),{
                {DialogKind::readout, "LATITUDE", format("%.5f DEG", world.latitude), 0, 0, 1, {}},
                {DialogKind::readout, "LONGITUDE", format("%.5f DEG", world.longitude), 0, 0, 1, {}},
                {DialogKind::button, "LOCAL TIME", current+"  >", 0, 0, 1,
                    [&clockDraft,time](Settings&, EngineControlInput&, float) { clockDraft=time; }},
                {DialogKind::readout, "SUN ELEVATION", format("%.1f DEG", world.solarElevation_deg),
                    world.solarElevation_deg, -90, 90, {}},
                {DialogKind::readout, "AIR", world.weatherValid ? format("%.1f C  %.0f %% RH", world.temperature_C,
                                                                         world.relativeHumidity * 100) : world.weatherStatus,
                    world.temperature_C, -80, 65, {}},
                {DialogKind::readout, "PRESSURE", format("%.2f KPA", world.pressure_kPa), world.pressure_kPa, 0, 120, {}},
                {DialogKind::readout, "WIND", format("%.1f M/S  %.0f DEG", world.windSpeed_m_s, world.windDirection_deg),
                    world.windSpeed_m_s, 0, 100, {}},
                {DialogKind::readout, "CLOUD", format("%.0f %%", world.cloudCover * 100), world.cloudCover, 0, 1, {}},
                {DialogKind::readout, "PRECIP", format("%.2f MM/H  SNOW %.2f", world.precipitation_mm_h,
                                                        world.snowfall_mm_h), world.precipitation_mm_h, 0, 100, {}},
            });
            if(!world.freeCamera) rows.insert(rows.end(),{
                {DialogKind::button, "SCALE", world.planetOverview ? "LOCAL WORKSHOP" : "WHOLE PLANET", 0, 0, 1,
                    [](Settings&, EngineControlInput& input, float) { input.planetViewToggle = true; }},
                {DialogKind::button, "WORKSHOP", "< PREVIOUS", 0, 0, 1,
                    [](Settings&, EngineControlInput& input, float) {
                        input.workshopLocationChange = -1;
                    }},
                {DialogKind::button, "WORKSHOP", "NEXT >", 0, 0, 1,
                    [](Settings&, EngineControlInput& input, float) {
                        input.workshopLocationChange = 1;
                    }},
            });
            rows.push_back({DialogKind::slider, "MINIMUM FPS", format("%.0f", settings.scenery.minimumFps),
                settings.scenery.minimumFps, 15, 60,
                [](Settings& s, EngineControlInput&, float v) { s.scenery.minimumFps=v; }, 1});
            return rows;
        }
        if (dialog == editorDialog) {
            return editorControls(editor);
        }
        std::vector<DialogControl> controls;
        const auto toggle = [&](const char* label, bool on, auto set) {
            controls.push_back({DialogKind::toggle, label, on ? "ON" : "OFF", on ? 1.0f : 0.0f, 0, 1,
                                [set](Settings& s, EngineControlInput&, float) { set(s); }});
        };
        const auto button = [&](const char* label, std::string caption, auto set) {
            controls.push_back({DialogKind::button, label, std::move(caption), 0, 0, 1,
                                [set](Settings& s, EngineControlInput&, float) { set(s); }});
        };
        const auto slider = [&](DialogControl control, auto set) {
            control.set = [set](Settings& s, EngineControlInput&, float value) { set(s, value); };
            controls.push_back(std::move(control));
        };
        switch (dialog) {
        case 0: {
            const auto& camera = settings.camera;
            const float exposure_ms = camera.exposure_s * 1000;
            slider({DialogKind::slider, "MOTION BLUR", exposure_ms < 0.05f ? "OFF" : format("%.1f MS", exposure_ms),
                    exposure_ms, 0, view_settings::maxExposure_s * 1000, {}},
                   [](Settings& s, float value) { s.camera.exposure_s = value < 0.05f ? 0.0f : value / 1000; });
            // The readout time and the scan frequency it makes
            const float readout_ms = camera.readout_s * 1000;
            slider({DialogKind::slider, "ROLLING SHUTTER",
                    readout_ms < 0.05f ? "GLOBAL" : format("%.0f HZ %.0f MS", 1000 / readout_ms, readout_ms),
                    readout_ms, 0, view_settings::maxReadout_s * 1000, {}},
                   [](Settings& s, float value) { s.camera.readout_s = value < 0.05f ? 0.0f : value / 1000; });
            slider({DialogKind::slider, "DEFINITION", format("%.0f %%", camera.definition * 100),
                    camera.definition * 100, 0, 100, {}},
                   [](Settings& s, float value) { s.camera.definition = value / 100; });
            button("", "DEFAULTS", [](Settings& s) { s.camera = {}; });
            toggle("X-RAY", settings.xray, [](Settings& s) { s.xray = !s.xray; });
            if (settings.xray) {
                using G = view_settings::XRayGroup;
                button("", "SHOW ALL X-RAY GROUPS", [](Settings& s) { s.xrayGroups.visible.fill(true); });
                button("", "HIDE ALL X-RAY GROUPS", [](Settings& s) { s.xrayGroups.visible.fill(false); });
                for (std::size_t g = 0; g < view_settings::xrayGroupNames.size(); ++g) {
                    const auto group = G(g);
                    toggle(view_settings::xrayGroupNames[g], settings.xrayGroups[group], [group](Settings& s) {
                        s.xrayGroups[group] = !s.xrayGroups[group];
                    });
                }
            }
            break;
        }
        case 1: {
            const auto& smoke = settings.smoke;
            toggle("SMOKE LINES", smoke.enabled, [](Settings& s) { s.smoke.enabled = !s.smoke.enabled; });
            const float percent = std::abs(smoke.position) * 100;
            const char* direction = smoke.position < 0 ? "LEFT" : "RIGHT";
            slider({DialogKind::slider, "LATERAL",
                    percent < 0.5f ? "MIDDLE" : format("%s %.0f %%", direction, percent), smoke.position, -1, 1, {}},
                   [](Settings& s, float value) { s.smoke.position = value; });
            slider({DialogKind::slider, "HEIGHT", format("%.2f M", smoke.height_m), smoke.height_m,
                    test_stand::minRakeHeight_m(smoke.horizontal, smoke.spacing), test_stand::maxRakeHeight_m, {}},
                   [](Settings& s, float value) { s.smoke.height_m = value; });
            button("RAKE", format("ROTATE 90 DEG  (%s)", smoke.horizontal ? "LEVEL" : "UPRIGHT"),
                   [](Settings& s) { s.smoke.horizontal = !s.smoke.horizontal; });
            slider({DialogKind::slider, "DIFFUSION", format("%.0f %%", smoke.diffusion * 100), smoke.diffusion * 100,
                    0, 100, {}},
                   [](Settings& s, float value) { s.smoke.diffusion = value / 100; });
            slider({DialogKind::slider, "NOZZLE GAP",
                    std::abs(smoke.spacing - 1) < 0.005f ? "NORMAL" : format("%.0f %%", smoke.spacing * 100),
                    smoke.spacing * 100, view_settings::minSmokeSpacing * 100, view_settings::maxSmokeSpacing * 100, {}},
                   [](Settings& s, float value) { s.smoke.spacing = value / 100; });
            break;
        }
        case 2: {
            const auto& engineer = settings.engineer;
            toggle("ENGINEER", engineer.enabled, [](Settings& s) { s.engineer.enabled = !s.engineer.enabled; });
            controls.push_back({DialogKind::cycle, "AVATAR", avatarName.empty() ? "PROCEDURAL" : avatarName, 0, 0, 1,
                                [](Settings&, EngineControlInput& input, float step) {
                                    input.avatarChange += step < 0 ? -1 : 1;
                                }});
            slider(lengthSlider("FORE / AFT", engineer.feet_m[0], ranges.engineerArea_m[0]),
                   [](Settings& s, float value) { s.engineer.feet_m[0] = value; });
            slider(lengthSlider("LEFT / RIGHT", engineer.feet_m[1], ranges.engineerArea_m[1]),
                   [](Settings& s, float value) { s.engineer.feet_m[1] = value; });
            slider(angleSlider("HEADING", engineer.heading_rad, 180),
                   [](Settings& s, float value) { s.engineer.heading_rad = value * DEG2RAD; });
            button("", "DEFAULT SPOT", [feet = ranges.engineerDefaultFeet_m,
                                        heading = ranges.engineerDefaultHeading_rad](Settings& s) {
                s.engineer.feet_m = feet;
                s.engineer.heading_rad = heading;
            });
            break;
        }
        default: {
            const auto& obstacle = settings.obstacle;
            toggle("IN FLOW", obstacle.enabled, [](Settings& s) { s.obstacle.enabled = !s.obstacle.enabled; });
            const int typeCount = std::max(1, int(ranges.obstacleNames.size()));
            const int type = ((obstacle.type % typeCount) + typeCount) % typeCount;
            controls.push_back({DialogKind::cycle, "TYPE",
                                std::size_t(type) < ranges.obstacleNames.size() ? ranges.obstacleNames[type] : "-", 0,
                                0, 1, [typeCount](Settings& s, EngineControlInput&, float step) {
                                    s.obstacle.type = ((s.obstacle.type + (step < 0 ? -1 : 1)) % typeCount + typeCount)
                                                      % typeCount;
                                }});
            constexpr std::array<const char*, 3> axes{"FORE / AFT", "LEFT / RIGHT", "UP / DOWN"};
            for (std::size_t axis = 0; axis < axes.size(); ++axis) {
                slider(lengthSlider(axes[axis], obstacle.offset_m[axis], ranges.obstacleOffset_m[axis]),
                       [axis](Settings& s, float value) { s.obstacle.offset_m[axis] = value; });
            }
            slider(angleSlider("YAW", obstacle.yaw_rad, 180),
                   [](Settings& s, float value) { s.obstacle.yaw_rad = value * DEG2RAD; });
            slider(angleSlider("PITCH", obstacle.pitch_rad, 90),
                   [](Settings& s, float value) { s.obstacle.pitch_rad = value * DEG2RAD; });
            slider(angleSlider("ROLL", obstacle.roll_rad, 180),
                   [](Settings& s, float value) { s.obstacle.roll_rad = value * DEG2RAD; });
            button("", "RESET POSE", [](Settings& s) {
                s.obstacle.offset_m = {};
                s.obstacle.yaw_rad = s.obstacle.pitch_rad = s.obstacle.roll_rad = 0;
            });
            break;
        }
        }
        return controls;
    }

    Rectangle dialogArea(std::size_t, float x, float y, std::size_t controlCount) {
        return {x, y, dialogWidth, dialogTitleHeight + 6 + float(controlCount) * dialogRowHeight + 10};
    }

    Rectangle dialogCloseBox(const Rectangle& dialog) {
        return {dialog.x + dialog.width - 34, dialog.y + 5, 16, 15};
    }

    Rectangle dialogRow(const Rectangle& dialog, std::size_t control) {
        return {dialog.x, dialog.y + dialogTitleHeight + 6 + float(control) * dialogRowHeight, dialog.width,
                dialogRowHeight};
    }

    Rectangle dialogSliderSlot(const Rectangle& row) {
        return {row.x + dialogSliderLeft, row.y + row.height / 2 - 2,
                row.width - dialogSliderLeft - dialogValueWidth - 14, 4};
    }

    // Where a control answers the mouse: the slider's slot, the lamp with its state, the button, or the whole
    // choice of a cycle (its left half steps back, its right half forward).
    Rectangle dialogHitArea(const Rectangle& row, const DialogControl& control) {
        if (control.kind == DialogKind::readout) {
            return {};
        }
        if (control.kind == DialogKind::slider) {
            const Rectangle slot = dialogSliderSlot(row);
            return {slot.x - 8, row.y, slot.width + 16, row.height};
        }
        const float left = control.label[0] == 0 ? row.x + 16 : row.x + dialogSliderLeft - 6;
        return {left, row.y + 4, row.x + row.width - 16 - left, row.height - 8};
    }

    float sliderValue(const Rectangle& row, const DialogControl& control, float mouseX) {
        const Rectangle slot = dialogSliderSlot(row);
        const float fraction = std::clamp((mouseX - slot.x) / slot.width, 0.0f, 1.0f);
        return control.minimum + fraction * (control.maximum - control.minimum);
    }

    void drawTextFitted10(const std::string& text, float x, float y, float maximumWidth, Color color, Align align) {
        std::string fitted = text;
        if (textWidth(fitted.c_str(), 10) > maximumWidth) {
            while (fitted.size() > 1 && textWidth((fitted + "~").c_str(), 10) > maximumWidth) {
                fitted.pop_back();
            }
            fitted += '~';
        }
        drawText(fitted.c_str(), x, y, 10, color, align);
    }

    // Raised brass push button with a stamped caption; lit (amber caption) while its dialog is open.
    void drawDialogButton(Rectangle area, const char* caption, bool lit, bool pressed) {
        DrawRectangleRec({area.x + 2, area.y + 3, area.width, area.height}, Fade(BLACK, 0.45f));
        const Rectangle face{area.x, area.y + (pressed ? 1.0f : 0.0f), area.width, area.height};
        DrawRectangleRec(face, pressed ? brassDark : brass);
        DrawRectangleRec({face.x, face.y, face.width, 2}, pressed ? brassDark : brassLight);
        DrawRectangleRec({face.x, face.y + face.height - 2, face.width, 2}, brassDark);
        DrawRectangleLinesEx(face, 1, brassDark);
        const float textY = face.y + face.height / 2 - 5;
        if (lit) {
            DrawRectangleRec({face.x + 4, face.y + 4, face.width - 8, face.height - 8}, {18, 18, 16, 255});
            drawText(caption, face.x + face.width / 2, textY, 10, lampAmber, Align::center);
        } else {
            drawStamped(caption, face.x + face.width / 2, textY, 10, Align::center);
        }
    }
}

EngineControlInput GUI::readInput(std::size_t magnetoCount, bool hasCoolingSystem, bool desk, bool editing, bool console) {
    EngineControlInput input;
    if (schematicRenamed) {
        auto& draft = schematicNameDraft;
        if ((IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL)) && IsKeyPressed(KEY_A)) {
            schematicNameSelected = true;
        }
        for (int ch = GetCharPressed(); ch != 0; ch = GetCharPressed()) {
            if (ch < 32 || ch > 126) continue;
            if (std::exchange(schematicNameSelected, false)) draft.clear();
            if (draft.size() < 64) draft += static_cast<char>(ch);
        }
        if (IsKeyPressed(KEY_BACKSPACE) || IsKeyPressedRepeat(KEY_BACKSPACE)) {
            if (std::exchange(schematicNameSelected, false)) draft.clear();
            else if (!draft.empty()) draft.pop_back();
        }
        const bool confirm = IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER);
        if (confirm) {
            const auto first = draft.find_first_not_of(' ');
            auto& edit = schematicEditFor(schematicGraph.nodes[*schematicRenamed]);
            auto label = first == std::string::npos ? std::string{} : draft.substr(first, draft.find_last_not_of(' ') - first + 1);
            if (edit.label != label) {
                input.drawingBefore = drawing();
                edit.label = std::move(label);
            }
        }
        if (confirm || IsKeyPressed(KEY_ESCAPE) || IsMouseButtonPressed(MOUSE_BUTTON_LEFT)
            || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
            schematicRenamed.reset();
            SetExitKey(KEY_ESCAPE);
        }
        return input;
    }
    if (schematicDragged) {
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            readSchematicInput(input);
            return input;
        }
        schematicDragged.reset();
    }
    if (schematicPanning) {
        if (desk && IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
            readSchematicInput(input);
            return input;
        }
        schematicPanning = false;
    }
    if (desk && propellerDraft) {
        readPropellerPage(input);
        return input;
    }
    if (editing && (IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL))) {
        const bool shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        if (IsKeyPressed(KEY_Z) || IsKeyPressed(KEY_Y)) {
            const bool redo = shift || IsKeyPressed(KEY_Y);
            if (redo ? canRedo : canUndo) input.historyStep = redo ? 1 : -1;
            return input;
        }
    }
    input.deleteSelection = editing && IsKeyPressed(KEY_DELETE);
    const float frameTime_s = std::min(GetFrameTime(), 0.1f);
    const bool fine = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    const float throttleRate = fine ? 0.1f : 0.5f;     // per second while the key is held
    const float mixtureRate = fine ? 0.05f : 0.25f;
    constexpr float volumeStep = 0.05f;                // per key press (repeats while held)
    if (IsKeyDown(KEY_UP)) {
        input.throttleChange += throttleRate * frameTime_s;
    }
    if (IsKeyDown(KEY_DOWN)) {
        input.throttleChange -= throttleRate * frameTime_s;
    }
    if (IsKeyPressed(KEY_PAGE_UP)) {
        input.throttleChange = 1;
    }
    if (IsKeyPressed(KEY_PAGE_DOWN)) {
        input.throttleChange = -1;
    }
    if (IsKeyDown(KEY_RIGHT)) {
        input.mixtureChange += mixtureRate * frameTime_s;
    }
    if (IsKeyDown(KEY_LEFT)) {
        input.mixtureChange -= mixtureRate * frameTime_s;
    }
    // Typed characters follow the keyboard layout, so + and - work wherever they are (and on the keypad).
    for (int character = GetCharPressed(); character != 0; character = GetCharPressed()) {
        if (character == '+' || character == '=') {
            input.volumeChange += volumeStep;
        } else if (character == '-' || character == '_') {
            input.volumeChange -= volumeStep;
        }
    }
    input.toggleMute = IsKeyPressed(KEY_V);
    input.toggleTipVortexSound = IsKeyPressed(KEY_T);
    input.togglePropwashSound = IsKeyPressed(KEY_W);
    const float pitchRate_deg_s = fine ? 2.0f : 8.0f;  // while a pitch key or button is held
    if (pitchShown && !governorOn && IsKeyDown(KEY_RIGHT_BRACKET)) {
        input.pitchChange_deg += pitchRate_deg_s * frameTime_s;
    }
    if (pitchShown && !governorOn && IsKeyDown(KEY_LEFT_BRACKET)) {
        input.pitchChange_deg -= pitchRate_deg_s * frameTime_s;
    }
    if (IsKeyPressed(KEY_B)) {
        input.audioBufferChange += fine ? -1 : 1;
    }
    if (IsKeyPressed(KEY_K)) {
        input.audioSampleRateChange += fine ? -1 : 1;
    }
    input.starterSwitch = IsKeyDown(KEY_D) ? 1 : IsKeyDown(KEY_S) ? -1 : 0;
    for (std::size_t magneto = 0; magneto < std::min<std::size_t>(magnetoCount, 9); ++magneto) {
        if (IsKeyPressed(KeyboardKey(KEY_ONE + int(magneto)))) {
            input.toggledMagnetos.push_back(magneto);
        }
    }
    input.toggleAllMagnetos = IsKeyPressed(KEY_M);
    input.toggleSupercharger = IsKeyPressed(KEY_U);
    input.toggleSuperchargerGear = IsKeyPressed(KEY_H);
    input.toggleSlowCrank = IsKeyPressed(KEY_N);
    input.togglePause = IsKeyPressed(KEY_P) || IsKeyPressed(KEY_SPACE);
    input.reset = IsKeyPressed(KEY_R);
    if (desk && IsKeyPressed(KEY_E)) {
        input.engineChange = fine ? -1 : 1;
    }
    if (IsKeyPressed(KEY_A)) {
        input.avatarChange = fine ? -1 : 1;
    }

    // The active console page owns pointer input before the instrument controls.
    const Layout layout = computeLayout(magnetoCount, hasCoolingSystem);
    const auto pointer = GetMousePosition();
#ifndef ENGINE_VULKAN_VIEW
    console = true;
#endif
    const bool clicked = IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
    const auto pageButton = [&](std::size_t index) {
        if (!CheckCollisionPointRec(pointer, layout.dialogButtons[index])) return false;
        SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
        return clicked;
    };
    const auto hit = [&](Rectangle r) {
        if (!CheckCollisionPointRec(pointer, r)) return false;
        SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
        return clicked;
    };
    if (capturing) {
        input = {};
        input.cancelProfile = hit(startTest);
        return input;
    }
    if (console && consolePage == ConsolePage::profiles) {
        const float w = float(GetScreenWidth()), h = float(GetScreenHeight());
        if (confirmDeletion) {
            input = {};
            if (hit(confirmTest(w, h, true))) { input.deleteProfile = true; slice = 0; confirmDeletion = false; }
            else if (hit(confirmTest(w, h, false))) confirmDeletion = false;
        } else if (pageButton(electricButton)) consolePage = ConsolePage::plots;
        else if (shownProfiles && shownProfiles->current()) {
            if (hit(olderTest) || hit(newerTest)) {
                input.profileStep = hit(olderTest) ? 1 : -1;
                slice = 0;
            } else if (hit(axisTest)) { pressureAxis = !pressureAxis; slice = 0; }
            else if (hit(deleteTest(w))) confirmDeletion = true;
            else if (hit(testSlice(w, -1)) || hit(testSlice(w, 1))) {
                const int count = int(testSlices(*shownProfiles->current(), pressureAxis).size());
                slice = (slice + count + (hit(testSlice(w, -1)) ? -1 : 1)) % count;
            }
        }
        return input;
    }
    if (console && consolePage != ConsolePage::instruments && pageButton(electricButton)) {
        consolePage = ConsolePage::instruments;
        cancelInteraction();
        return input;
    }
    if (console && consolePage == ConsolePage::plots) {
        if (hit(startTest)) {
            // Release Escape while the console's input frame is still bound.
            cancelInteraction();
            input.startProfile = true;
        }
        if (hit(openProfiles)) showProfiles();
        return input;
    }
    if (console && consolePage == ConsolePage::instruments) {
        const bool electric = pageButton(electricButton);
        if (electric || pageButton(plotsButton)) {
            consolePage = electric ? ConsolePage::electric : ConsolePage::plots;
            breakerFirstRow = 0;
            cancelInteraction();
            return input;
        }
    }
    if (console && consolePage == ConsolePage::electric) {
#ifdef ENGINE_VULKAN_VIEW
        for (std::size_t i = 0; i < supplyControls.size(); ++i) {
            const auto tile = supplyTile(i);
            if (!CheckCollisionPointRec(pointer, tile)) continue;
            const bool down = CheckCollisionPointRec(pointer, supplyArrow(tile, false));
            if (i == 0 || down || CheckCollisionPointRec(pointer, supplyArrow(tile, true))) {
                SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
                if (clicked) {
                    input.supplyControl = supplyControls[i];
                    input.decreaseSupply = down;
                }
            }
            return input;
        }
#endif
        const auto controls = breakerControls(shownElectrics);
        const auto rows = breakerVisibleRows(float(GetScreenHeight()));
        const auto totalRows = (controls.size() + breakerColumns - 1) / breakerColumns;
        const auto maxRow = totalRows > rows ? totalRows - rows : 0;
        breakerFirstRow = std::min(breakerFirstRow, maxRow);
        if (CheckCollisionPointRec(pointer, {0, 0, float(GetScreenWidth()), float(GetScreenHeight())})) {
            const auto wheel = GetMouseWheelMove();
            if (wheel > 0 && breakerFirstRow > 0) --breakerFirstRow;
            if (wheel < 0 && breakerFirstRow < maxRow) ++breakerFirstRow;
            for (std::size_t cell = 0; cell < rows * breakerColumns; ++cell) {
                const auto index = breakerFirstRow * breakerColumns + cell;
                if (index >= controls.size()) break;
                const auto& control = controls[index];
                if (control.kind != DialogKind::toggle ||
                        !CheckCollisionPointRec(pointer, breakerTile(cell, float(GetScreenWidth())))) continue;
                SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
                if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                    auto settings = shownSettings.value_or(Settings{});
                    control.set(settings, input, 0);
                }
                break;
            }
        }
        return input;
    }
    if (!hasCoolingSystem && draggedLever == 2) {
        draggedLever = -1;
    }
    const bool dialogsTookMouse = readDialogInput(input, desk);
    bool overDialogButton = false;
#ifndef ENGINE_VULKAN_VIEW
    if (!dialogsTookMouse) {
        for (std::size_t dialog = 0; dialog < dialogCaptions.size(); ++dialog) {
            if (dialogAvailable(dialog)
                && CheckCollisionPointRec(GetMousePosition(), layout.dialogButtons[dialog])) {
                overDialogButton = true;
                if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                    auto& state = dialogs[dialog];
                    state.open = !state.open;
                    std::erase(dialogOrder, Dialog(dialog));
                    if (state.open) {
                        dialogOrder.push_back(Dialog(dialog));
                    }
                }
            }
        }
    }
#endif
    if (desk) {
        draggedLever = -1;
        if (dialogsTookMouse || overDialogButton) return input;
        const bool previous = CheckCollisionPointRec(pointer, layout.previousEngineButton);
        if (previous || CheckCollisionPointRec(pointer, layout.nextEngineButton)) {
            SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
            if (clicked) input.engineChange = previous ? -1 : 1;
        } else if (shownEditor) {
            readSchematicInput(input);
        }
        return input;
    }
    const Vector2 mouse = dialogsTookMouse ? Vector2{-1e6f, -1e6f} : GetMousePosition();
    const bool mouseDown = !dialogsTookMouse && IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    const bool mousePressed = !dialogsTookMouse && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
    const float wheel = dialogsTookMouse ? 0.0f : GetMouseWheelMove();
    const bool overStarter = CheckCollisionPointRec(mouse, starterSwitchHitArea(layout.starterButton));
    const bool overSlowCrank = CheckCollisionPointRec(mouse, labelledLampHitArea(layout.slowCrankLamp));
    const bool overSupercharger =
        blowerClutchShown && CheckCollisionPointRec(mouse, labelledLampHitArea(layout.superchargerLamp));
    const bool overSuperchargerGear =
        superchargerShown && CheckCollisionPointRec(mouse, labelledLampHitArea(layout.superchargerGearLamp));
    bool hovering = overStarter || overSlowCrank || overSupercharger || overSuperchargerGear;
    const auto service = [&](ServiceButton button) {
        if (!console || button.width <= 0 ||
            !CheckCollisionPointRec(mouse, {button.x, button.y, button.width, button.height})) return false;
        hovering = true;
        input.switchClicked |= mousePressed;
        return mousePressed;
    };
    input.replenishOil = service(oilService);
    input.replenishCoolant = service(coolantService);
    const int activePair = governorOn ? 0 : 2;
    hovering = hovering || overDialogButton
               || (pitchShown && (CheckCollisionPointRec(mouse, layout.governorSwitch)
                                  || CheckCollisionPointRec(mouse, layout.pushButtons[activePair])
                                  || CheckCollisionPointRec(mouse, layout.pushButtons[activePair + 1])));
    if (mousePressed) {
        for (std::size_t lever = 0; lever < (hasCoolingSystem ? 3u : 2u); ++lever) {
            if (CheckCollisionPointRec(mouse, leverHitArea(layout.leverSlots[lever]))) {
                draggedLever = int(lever);
            }
        }
        for (std::size_t magneto = 0; magneto < layout.magnetoSwitches.size(); ++magneto) {
            if (CheckCollisionPointRec(mouse, magnetoHitArea(layout, magneto))) {
                input.toggledMagnetos.push_back(magneto);
            }
        }
        input.toggleSlowCrank = input.toggleSlowCrank != overSlowCrank;
        input.toggleSupercharger = input.toggleSupercharger != overSupercharger;
        input.toggleSuperchargerGear = input.toggleSuperchargerGear != overSuperchargerGear;
        input.toggleGovernor = pitchShown && CheckCollisionPointRec(mouse, layout.governorSwitch);
    }
    if (pitchShown && (mouseDown || mousePressed)) {
        const int base = governorOn ? 0 : 2;
        for (int i = 0; i < 2; ++i) {
            const auto& rect = layout.pushButtons[base + i];
            if (std::hypot(mouse.x - rect.x - 15, mouse.y - rect.y - 15) > 15) continue;
            const float sign = i ? 1.f : -1.f;
            if (governorOn) {
                const float rpmStep = mousePressed ? (fine ? 1.f : 10.f) : (fine ? 100.f : 400.f) * frameTime_s;
                input.governorRPMChange = sign * rpmStep;
            } else {
                input.pitchChange_deg = sign * (mousePressed ? .25f : pitchRate_deg_s * frameTime_s);
            }
            input.switchClicked |= mousePressed;
        }
    }
    if (!mouseDown) {
        draggedLever = -1;
    }
    if (draggedLever >= 0) {
        const Rectangle& slot = layout.leverSlots[std::size_t(draggedLever)];
        const float position = std::clamp(1 - (mouse.y - slot.y) / slot.height, 0.0f, 1.0f);
        (draggedLever == 0 ? input.throttlePosition : draggedLever == 1 ? input.mixturePosition
                                                                       : input.radiatorPosition) = position;
    }
    if (input.starterSwitch == 0 && mouseDown && overStarter) {
        input.starterSwitch = mouse.y < layout.starterButton.y ? 1 : -1;   // the upper / lower half of the switch
    }

    for (std::size_t i = 0; i < (hasCoolingSystem ? 3u : 2u); ++i) {
        const auto& slot = layout.leverSlots[i];
        hovering = hovering || CheckCollisionPointRec(mouse, leverHitArea(slot));
    }
    for (std::size_t magneto = 0; magneto < layout.magnetoSwitches.size(); ++magneto) {
        hovering = hovering || CheckCollisionPointRec(mouse, magnetoHitArea(layout, magneto));
    }
    hovering = hovering || (dialogsTookMouse && (activeControl >= 0 || draggedDialog >= 0));
    SetMouseCursor(hovering || draggedLever >= 0 ? MOUSE_CURSOR_POINTING_HAND : MOUSE_CURSOR_DEFAULT);
    return input;
}

void GUI::update(const EngineDashboardData& data, float seconds) {
    shownSettings = data.viewSettings;
    setEditorOpen(data.editor.has_value());
    shownRanges = data.viewRanges;
    shownAvatarName = data.avatarName;
    shownAudio = data.audio;
    shownAir = data.air;
    shownWorld = data.world;
    shownProfiles = data.profiles;
    capturing = data.capture.active();
    canUndo = data.canUndo;
    canRedo = data.canRedo;
    shownElectrics = data.electrics;
    shownEditor = data.editor;
    shownPropeller = data.propellerDesign;
    shownRatio = data.gearRatio;
    shownHubX = data.hubX_m;
    shaftStart = data.shaftStart_m;
    independentIgnition = data.independentIgnition;
    shownGauges = data.ranges;
    governorOn = data.propellerPitch && data.propellerPitch->governorEnabled;
    pitchShown = data.propellerPitch.has_value();
    superchargerShown = data.supercharger && !data.supercharger->fixedDrive;
    blowerClutchShown = superchargerShown && !data.supercharger->permanentDrive;

    // History of the strip charts; a jump back in time means the engine was reset.
    if (!history.empty() && data.simulatedTime_s < history.back().time_s) {
        history.clear();
    }
    if (history.empty() || data.simulatedTime_s > history.back().time_s) {
        history.push_back({data.simulatedTime_s, data.crankshaftRPM, data.propellerRPM, data.manifoldPressure_kPa,
                           data.power_kW, data.fuelFlow_kg_h, data.exhaustTemperature_K,
                           data.cylinderHeadTemperature_K, data.oilTemperature_K, data.coolantTemperature_K});
        if (data.engineBlockPose) {
            const auto& [x, y, z] = data.engineBlockPose->position_m;
            history.back().x_mm = 1000 * x;
            history.back().y_mm = 1000 * y;
            history.back().z_mm = 1000 * z;
        }
    }
    while (!history.empty() && history.front().time_s < data.simulatedTime_s - historyWindow_s) {
        history.pop_front();
    }

    const bool powered = data.instrumentBusPowered;
    const float power_kW = powered ? data.power_kW : 0.0f;
    const float fuelFlow_kg_h = powered ? data.fuelFlow_kg_h : 0.0f;
    const float airFuelRatio = powered ? data.airFuelRatio : 0.0f;
    const bool mixtureCut = powered && !(airFuelRatio > 0);
    const float blowerRPM = powered && data.supercharger ? data.supercharger->impellerRPM : 0.0f;

    // Instrument needles have some inertia, including when a powered gauge falls back to its stop.
    const std::array<float, 12> needleTargets{
        data.crankshaftRPM, data.propellerRPM, data.manifoldPressure_kPa, power_kW, fuelFlow_kg_h,
        mixtureCut ? (data.diesel ? 120.f : 20.f) : airFuelRatio, data.exhaustTemperature_K, data.cylinderHeadTemperature_K,
        data.oilTemperature_K, data.coolantTemperature_K,
        data.supercharger ? data.supercharger->interstagePressure_kPa : 0.0f, blowerRPM};
    const float needleResponse = std::min(1.0f, seconds * 10);
    for (std::size_t needle = 0; needle < needles.size(); ++needle) {
        const float target = std::isfinite(needleTargets[needle]) ? needleTargets[needle] : 0.0f;
        needles[needle] = needlesPrimed ? needles[needle] + (target - needles[needle]) * needleResponse : target;
    }
    needlesPrimed = true;
}

void GUI::drawFrameStats() const {
    const auto& stats = frameMonitor.stats();
    char fps[32] = "-- FPS", ram[32] = "RAM --";
    if (stats.fps > 0) std::snprintf(fps, sizeof(fps), "%.1f FPS", stats.fps);
    if (stats.residentMiB) std::snprintf(ram, sizeof(ram), "RAM %.0f MiB", *stats.residentMiB);
    // Stay in the strip above the navigation buttons, including at narrow aspects.
    const float right = float(GetScreenWidth()) - 18;
    DrawRectangleRec({right - 202, 0, 202, 17}, {18, 29, 33, 224});
    drawText(fps, right - 122, 2, 12, cream, Align::right);
    drawText(ram, right - 6, 2, 12, brassLight, Align::right);
}

void GUI::draw(const EngineDashboardData& data, bool desk, bool active) {
    const Layout layout = computeLayout(data.magnetosEnabled.size(), data.hasCoolingSystem);
    const float width = float(GetScreenWidth());
    const float height = float(GetScreenHeight());

#ifndef ENGINE_VULKAN_VIEW
    BeginDrawing();
    const auto present = [&] {
        drawFrameStats();
        EndDrawing();
        frameMonitor.presented();
    };
    ClearBackground(panelColor);
    drawTiled(crackleTexture, {0, 0, width, height}, 0.08f);
    drawTiled(grainTexture, {0, 0, width, height}, 0.03f);
    const bool console = true;
#else
    const bool console = !desk;
#endif
    if (console && consolePage != ConsolePage::instruments) {
        drawConsolePage(data);
#ifndef ENGINE_VULKAN_VIEW
        present();
#endif
        return;
    }
#ifdef ENGINE_VULKAN_VIEW
    ClearBackground(desk ? blueprintPaper : panelColor);
    if (desk) {
        for (int x = 0; x < int(width); x += 24) DrawLine(x, 0, x, int(height), Fade(blueprintInk, x % 120 ? 0.20f : 0.40f));
        for (int y = 0; y < int(height); y += 24) DrawLine(0, y, int(width), y, Fade(blueprintInk, y % 120 ? 0.20f : 0.40f));
        DrawRectangleLinesEx({8, 8, width - 16, height - 16}, 2, blueprintInk);
        drawText(propellerDraft ? "DRAWING 02 / PROPELLER" : "DRAWING 01 / POWERPLANT & SYSTEMS", width - 20, height - 25, 14, blueprintInk, Align::right);
        if (!data.schematicScene) {
            drawText("DESIGN OFFICE", width / 2, height / 2 - 24, 44, blueprintInk, Align::center);
            return;
        }
    }
#endif

    const auto drawInsetPlate = [](const Rectangle& plate, const char* label) {
        DrawRectangleRec({plate.x + 2, plate.y + 3, plate.width, plate.height}, Fade(BLACK, 0.4f));
        DrawRectangleRec(plate, brassDark);
        DrawRectangleRec({plate.x + 2, plate.y + 2, plate.width - 4, plate.height - 4}, {18, 18, 16, 255});
        drawEngraved(label, plate.x + 10, plate.y + plate.height / 2 - 5, 10, dimCream);
    };
    // Header: engine selector, status, drum counter and console pages
    {
        const Rectangle& header = layout.header;
        drawPlate(header);
        const Rectangle& nameplate = layout.nameplate;
        DrawRectangleRec({nameplate.x + 2, nameplate.y + 3, nameplate.width, nameplate.height}, Fade(BLACK, 0.4f));
        DrawRectangleRec(nameplate, brass);
        DrawRectangleRec({nameplate.x, nameplate.y, nameplate.width, 2}, brassLight);
        DrawRectangleRec({nameplate.x, nameplate.y + nameplate.height - 2, nameplate.width, 2}, brassDark);
        const bool selector = desk && !propellerDraft;
        const float nameWidth = selector ? layout.nextEngineButton.x - layout.previousEngineButton.x
                                           - layout.previousEngineButton.width - 8 : nameplate.width - 32;
        const float nameSize = textWidth(data.engineName.c_str(), 20) <= nameWidth ? 20.0f : 10.0f;
        drawStamped(data.engineName.c_str(), nameplate.x + nameplate.width / 2,
                    nameplate.y + nameplate.height / 2 - nameSize / 2, nameSize, Align::center);
        drawScrew({nameplate.x + 8, nameplate.y + nameplate.height / 2}, 3);
        drawScrew({nameplate.x + nameplate.width - 8, nameplate.y + nameplate.height / 2}, 3);
        if (selector) {
            drawSideArrowButton(layout.previousEngineButton, false, isPressedOver(layout.previousEngineButton));
            drawSideArrowButton(layout.nextEngineButton, true, isPressedOver(layout.nextEngineButton));
        }
        if (console) {
            const auto electric = layout.dialogButtons[electricButton];
            drawDialogButton(electric, "ELECTRIC", false, isPressedOver(electric));
            const auto plots = layout.dialogButtons[plotsButton];
            drawDialogButton(plots, "PLOTS", false, isPressedOver(plots));
        }
        float messageLeft = nameplate.x + nameplate.width + 20;
#ifndef ENGINE_VULKAN_VIEW
        for (std::size_t dialog = 0; dialog < dialogCaptions.size(); ++dialog) {
            if (dialogAvailable(dialog)) {
                drawDialogButton(layout.dialogButtons[dialog], dialogCaptions[dialog], dialogs[dialog].open,
                                 isPressedOver(layout.dialogButtons[dialog]));
            }
        }
#endif
        const float counterLeft = drawCounter(header.x + header.width - 20, nameplate.y + nameplate.height / 2,
                                              data.simulatedTime_s);
        const char* message = data.incomplete ? "INCOMPLETE DESIGN - SIMULATION PAUSED" : data.status.c_str();
        if (!data.incomplete && data.status.empty() && data.skippedRealTime_s > 0.05) {
            message = format("SLOWER THAN REAL TIME: %.1f S SKIPPED", data.skippedRealTime_s);
        }
        if (message[0] != 0) {
            const float left = messageLeft;
            const float right = counterLeft - 16;
            drawFitted(message, (left + right) / 2, nameplate.y + nameplate.height / 2, right - left, lampAmber,
                       Align::center);
        }
    }

    if (desk && data.schematicScene && data.viewSettings) {
        if (propellerDraft) drawPropellerPage();
        else {
            drawSchematic(data, layout.header.y + layout.header.height + 8);
            if (active) drawDialogs(data, desk);
        }
#ifndef ENGINE_VULKAN_VIEW
        present();
#endif
        return;
    }

    // Lever quadrant: throttle, mixture and propeller pitch
    const bool powered = data.instrumentBusPowered;
    const float power_kW = powered ? data.power_kW : 0.0f;
    const float fuelFlow_kg_h = powered ? data.fuelFlow_kg_h : 0.0f;
    const float airFuelRatio = powered ? data.airFuelRatio : 0.0f;
    const bool mixtureCut = powered && !(airFuelRatio > 0);
    const float blowerRPM = powered && data.supercharger ? data.supercharger->impellerRPM : 0.0f;
    {
        drawPlate(layout.quadrantPlate);
        drawLever(layout.leverSlots[0], data.throttle, {32, 32, 30, 255}, data.diesel ? "RACK" : "THROTTLE", "OPEN", "IDLE",
                  format("%3.0f%%", data.throttle * 100));
        drawLever(layout.leverSlots[1], data.mixture, {170, 38, 28, 255}, data.diesel ? "FUEL" : "MIXTURE", data.diesel ? "RUN" : "RICH", "CUT-OFF",
                  format("%3.0f%%", data.mixture * 100));
        if (data.hasCoolingSystem) {
            drawLever(layout.leverSlots[2], data.radiatorOpening, {37, 97, 154, 255}, "COOLANT", "OPEN", "SHUT",
                      format("%3.0f%%", data.radiatorOpening * 100));
        }
        if (pitchShown) {
            const auto& pitch = *data.propellerPitch;
            drawInsetPlate(layout.pitchPlate, "");
            const auto& sw = layout.governorSwitch;
            drawToggle({sw.x + 14, sw.y + 16}, governorOn, .8f);
            drawText("GOV", sw.x + 46, sw.y + 2, 10, dimCream, Align::center);
            drawText(governorOn ? "ON" : "OFF", sw.x + 46, sw.y + 16, 12,
                     governorOn ? brassLight : cream, Align::center);
            for (int i = 0; i < 4; ++i)
                drawPitchButton(layout.pushButtons[i], i % 2 != 0, (i < 2) == governorOn);
            const float x = layout.pushButtons[0].x + 64, y = layout.pitchPlate.y;
            drawText("RPM", x, y + 7, 10, dimCream, Align::center);
            drawText(format("%.0f", pitch.governorRPM), x, y + 21, 12,
                     governorOn ? cream : plateHighlight, Align::center);
            const bool pending = !governorOn && std::abs(pitch.commanded_deg - pitch.bladeAngle_deg) > .05f;
            drawText(pending ? format("SET %.1f", pitch.commanded_deg) : "PITCH",
                     x + 141, y + 7, 10, pending ? brassLight : dimCream, Align::center);
            drawText(format("%.1f DEG", pitch.bladeAngle_deg), x + 141, y + 21, 10, cream, Align::center);
        }
    }

    // Tachometer
    {
        const Rectangle& plate = layout.tachPlate;
        drawPlate(plate);
        const float radius = std::min(plate.width, plate.height) / 2 - 22;
        drawTachometer({plate.x + plate.width / 2, plate.y + plate.height / 2}, radius, data.ranges,
                       data.crankshaftRPM, needles[0]);
        const auto& gear = layout.gearWindow;
        drawEngraved("CRANK / PROP", gear.x + gear.width / 2, gear.y - 9, 10, dimCream, Align::center);
        drawText(format("%.3f : 1", data.gearRatio), gear.x + gear.width / 2, gear.y + 6, 12, cream, Align::center);
        drawFuelGauge(layout, data.fuelReserve_kg, data.fuelCapacity_kg);
        drawLamp(layout.overspeedLamp, lampRadius, lampRed, data.overspeed);
        drawEngraved("OVERSPEED", layout.overspeedLamp.x + 14, layout.overspeedLamp.y - 5, 10, cream);
    }

    // Magneto switches, starter and pause lamp
    {
        const Rectangle& plate = layout.switchPlate;
        drawPlate(plate);
        drawEngraved(data.diesel ? "DIESEL" : "MAGNETOS", plate.x + 18, plate.y + 8, 10, cream);
        if (!data.diesel) drawEngraved("ON", plate.x + 18, plate.y + 26, 10, dimCream);
        if (!data.diesel) drawEngraved("OFF", plate.x + 18, plate.y + 56, 10, dimCream);
        for (std::size_t magneto = 0; magneto < layout.magnetoSwitches.size(); ++magneto) {
            const Vector2 base = layout.magnetoSwitches[magneto];
            drawToggle(base, data.magnetosEnabled[magneto]);
            drawEngraved(format("%zu", magneto + 1), base.x, base.y + 20, 10, dimCream, Align::center);
        }
        if (data.inertiaStarter) {
            drawStarterSwitch(layout.starterButton, data.starterSwitch);
            drawInertiaStarter(layout.starterButton, *data.inertiaStarter);
        } else {
            drawStarterButton(layout.starterButton, data.starterSwitch != 0);
            drawEngraved(data.pullStarter ? "PULL CORD" : "STARTER", layout.starterButton.x + 26, layout.starterButton.y - 5, 10, cream);
        }
        drawLamp(layout.pauseLamp, lampRadius, lampAmber, data.paused);
        drawEngraved("PAUSED", layout.pauseLamp.x + 16, layout.pauseLamp.y - 5, 10, cream);
    }

    // Engine instruments: as many columns as give the dials the largest size.
    {
        const Rectangle& plate = layout.gaugePlate;
        drawPlate(plate);
        // An engine without the system gets a blanking plate instead of the gauge.
        const auto drawBlank = [&](Vector2 position, float radius, const char* first, const char* second) {
            const Rectangle blank{position.x - radius * 0.8f, position.y - 18, radius * 1.6f, 36};
            DrawRectangleRec({blank.x + 2, blank.y + 3, blank.width, blank.height}, Fade(BLACK, 0.4f));
            DrawRectangleRec(blank, brassDark);
            drawScrew({blank.x + 7, blank.y + blank.height / 2}, 2.5f);
            drawScrew({blank.x + blank.width - 7, blank.y + blank.height / 2}, 2.5f);
            drawEngraved(first, position.x, blank.y + 6, 10, cream, Align::center);
            drawEngraved(second, position.x, blank.y + 20, 10, dimCream, Align::center);
        };
        const bool boosted = data.supercharger.has_value();
        oilService = coolantService = {};
        const auto servicePlate = [&](Vector2 c, float r, const char* name, EngineDashboardData::FluidReading tank,
                                      ServiceButton& button) {
            const bool low = tank.level < 1;
            const auto label = format("%s %d%%", name, int(std::floor(100 * tank.level)));
            const float top = c.y + r + 10;
            if (!low) {
                drawEngraved(label, c.x, top + 6, 16, cream, Align::center);
                return;
            }
            const float width = std::min(152.f, 2 * r + 24);
            button = {c.x - width / 2, top, width, 30};
            DrawRectangleRec({button.x, top, width, 30}, brassDark);
            DrawRectangleRec({button.x + 1, top + 1, width - 2, 28}, {38, 41, 37, 255});
            drawText(label, c.x, top + 2, 12, cream, Align::center);
            const auto action = tank.loss_kg_s > 0 ? format("REFILL  -%.0f G/S", tank.loss_kg_s * 1000)
                                                   : "REFILL";
            drawText(action, c.x, top + 16, 10, tank.loss_kg_s > 0 ? RED : cream, Align::center);
        };
        std::vector<std::function<void(Vector2, float)>> gauges;
        gauges.push_back([&](Vector2 c, float r) {
            drawGauge(c, r, "MANIFOLD", "KPA",
                      {.minimum = 0, .maximum = boosted ? 240.0f : 120.0f, .majorStep = boosted ? 40.0f : 20.0f,
                       .minorDivisions = 2, .greenFrom = 50, .greenTo = boosted ? 200.0f : 105.0f,
                       .redFrom = boosted ? 220.0f : 0.0f},
                      needles[2], format("%.1f", data.manifoldPressure_kPa));
        });
        gauges.push_back([&](Vector2 c, float r) {
            drawGauge(c, r, "POWER", "KW",
                      {.minimum = 0, .maximum = data.ranges.powerMaximum_kW, .majorStep = data.ranges.powerStep_kW,
                       .minorDivisions = 5},
                      needles[3], format("%.1f", power_kW));
        });
        gauges.push_back([&](Vector2 c, float r) {
            drawGauge(c, r, "FUEL FLOW", "KG/H",
                      {.minimum = 0, .maximum = data.ranges.fuelFlowMaximum_kg_h,
                       .majorStep = data.ranges.fuelFlowStep_kg_h, .minorDivisions = 2},
                      needles[4], format("%.1f", fuelFlow_kg_h));
        });
        gauges.push_back([&](Vector2 c, float r) {
            drawGauge(c, r, "AIR/FUEL", "RATIO",
                      data.diesel ? Dial{.minimum = 0, .maximum = 120, .majorStep = 20, .minorDivisions = 4,
                                         .greenFrom = 18, .greenTo = 100}
                                  : Dial{.minimum = 8, .maximum = 20, .majorStep = 2, .minorDivisions = 2,
                                         .greenFrom = 12, .greenTo = 16},
                      needles[5], mixtureCut ? "CUT" : format("%.1f", airFuelRatio));
        });
        gauges.push_back([&](Vector2 c, float r) {
            drawGauge(c, r, "EXH. GAS", "K x100",
                      {.minimum = 200, .maximum = 1600, .majorStep = 200, .minorDivisions = 2, .labelDivisor = 100,
                       .redFrom = 1400},
                      needles[6], format("%.0f K", data.exhaustTemperature_K));
        });
        gauges.push_back([&](Vector2 c, float r) {
            drawGauge(c, r, "CYL. HEAD", "K x100",
                      {.minimum = 200, .maximum = 700, .majorStep = 100, .minorDivisions = 4, .labelDivisor = 100,
                       .greenFrom = 300, .greenTo = 500, .redFrom = 550},
                      needles[7], format("%.0f K", data.cylinderHeadTemperature_K));
        });
        gauges.push_back([&](Vector2 c, float r) {
            if (!data.hasLubricationSystem) {
                drawBlank(c, r, "OIL IN FUEL", "TOTAL-LOSS LUBRICATION");
                return;
            }
            drawGauge(c, r, "", "K x100",
                      {.minimum = 200, .maximum = 500, .majorStep = 100, .minorDivisions = 4, .labelDivisor = 100,
                       .greenFrom = 340, .greenTo = 390, .redFrom = 400},
                      needles[8], format("%.0f K", data.oilTemperature_K));
            servicePlate(c, r, "OIL", data.oilTank, oilService);
            drawText(format("%.0f KPA", data.oilPressure_kPa), c.x, c.y + r * 0.6f + 9, 10, dimCream, Align::center);
        });
        gauges.push_back([&](Vector2 c, float r) {
            if (!data.hasCoolingSystem) {
                drawBlank(c, r, "AIR COOLED", "NO COOLANT");
                return;
            }
            drawGauge(c, r, "", "K x100",
                      {.minimum = 200, .maximum = 500, .majorStep = 100, .minorDivisions = 4, .labelDivisor = 100,
                       .greenFrom = 340, .greenTo = 380, .redFrom = 390},
                      needles[9], format("%.0f K", data.coolantTemperature_K));
            servicePlate(c, r, "COOLANT", data.coolantTank, coolantService);
            drawText(format(data.coolantBoiling ? "BOIL %.1f L/MIN" : "RAD %.1f L/MIN", data.radiatorFlow_m3_s * 60000),
                     c.x, c.y + r * 0.6f + 9, 10, data.coolantBoiling ? RED : dimCream, Align::center);
        });
        if (boosted) {
            gauges.push_back([&](Vector2 c, float r) {
                drawGauge(c, r, data.supercharger->singleStage ? "BLOWER IN" : "INTERSTAGE", "KPA",
                          {.minimum = 0, .maximum = 200, .majorStep = 40, .minorDivisions = 2},
                          needles[10], format("%.1f", data.supercharger->interstagePressure_kPa));
            });
            gauges.push_back([&](Vector2 c, float r) {
                drawGauge(c, r, "BLOWER", "RPM x1000",
                          {.minimum = 0, .maximum = 30000, .majorStep = 5000, .minorDivisions = 5,
                           .labelDivisor = 1000, .redFrom = 26000},
                          needles[11], format("%.0f", blowerRPM));
            });
        }
        const std::size_t count = gauges.size();
        // The dial's title sits under it, so a cell is taller than its dial.
        const auto dialRadius = [&](std::size_t columns) {
            const std::size_t rows = (count + columns - 1) / columns;
            return std::min(plate.width / float(columns) / 2 - 16, plate.height / float(rows) / 2 - 30);
        };
        std::size_t columns = 1;
        for (std::size_t candidate = 2; candidate <= count; ++candidate) {
            if (dialRadius(candidate) > dialRadius(columns)) {
                columns = candidate;
            }
        }
        const std::size_t rows = (count + columns - 1) / columns;
        const float cellWidth = plate.width / float(columns);
        const float cellHeight = plate.height / float(rows);
        const float radius = dialRadius(columns);
        for (std::size_t gauge = 0; gauge < count; ++gauge) {
            const float column = float(gauge % columns);
            const float row = float(gauge / columns);
            gauges[gauge]({plate.x + cellWidth * (column + 0.5f), plate.y + cellHeight * (row + 0.5f) - 14}, radius);
        }
    }

    // Drive switches: slow cranking and the supercharger's clutch and gear
    {
        const Rectangle& plate = layout.drivePlate;
        drawPlate(plate);
        const auto lamp = [&](Vector2 position, Color color, bool on, const char* label) {
            drawLamp(position, lampRadius, color, on);
            drawEngraved(label, position.x + 14, position.y - 5, 10, cream);
        };
        const auto toggle = [&](Vector2 position, bool on, const char* label) {
            drawToggle(position, on, 0.5f);
            drawEngraved(label, position.x + 14, position.y - 5, 10, cream);
        };
        toggle(layout.slowCrankLamp, data.slowCrank, "SLOW CRANK");
        if (superchargerShown) {
            const auto& blower = *data.supercharger;
            if (blowerClutchShown) toggle(layout.superchargerLamp, blower.engaged, "BLOWER CLUTCH");
            else drawEngraved("DIRECT DRIVE", layout.superchargerLamp.x, layout.superchargerLamp.y - 5, 10, cream);
            toggle(layout.superchargerGearLamp, blower.highGear, blower.highGear ? "F.S. GEAR" : "M.S. GEAR");
            lamp(layout.superchargerSlipLamp, lampRed, blower.slipping, "CLUTCH SLIP");
            const float textLeft = layout.superchargerSlipLamp.x + 120;
            drawFitted(format("EYE %.0f  INTER %.0f  DELIVERY %.0f KPA  %.0f KW", blower.inletPressure_kPa,
                              blower.interstagePressure_kPa, blower.deliveryPressure_kPa, blower.power_kW),
                       textLeft, layout.superchargerSlipLamp.y, plate.x + plate.width - 16 - textLeft, dimCream,
                       Align::left);
        } else if (data.supercharger) {
            const auto& b = *data.supercharger;
            drawEngraved(format("FIXED DRIVE   %.0f RPM    INLET %.0f    DELIVERY %.0f KPA    %.0f KW",
                                b.impellerRPM, b.inletPressure_kPa, b.deliveryPressure_kPa, b.power_kW),
                         layout.superchargerLamp.x - 8, layout.superchargerLamp.y - 5, 10, cream);
        } else {
            drawEngraved("NO SUPERCHARGER", layout.superchargerLamp.x - 8, layout.superchargerLamp.y - 5, 10,
                         dimCream);
        }
    }

    // Footer: placard with the key bindings
    {
        const Rectangle& footer = layout.footer;
        DrawRectangleRec({footer.x + 3, footer.y + 4, footer.width, footer.height}, Fade(BLACK, 0.4f));
        DrawRectangleRec(footer, brassDark);
        DrawRectangleRec({footer.x + 2, footer.y + 2, footer.width - 4, footer.height - 4}, {18, 18, 16, 255});
        drawScrew({footer.x + 10, footer.y + footer.height / 2}, 3.5f);
        drawScrew({footer.x + footer.width - 10, footer.y + footer.height / 2}, 3.5f);
        const float textLeft = footer.x + 24;
        drawText("[UP/DOWN] THROTTLE   [PGUP/PGDN] FULL/IDLE   [LEFT/RIGHT] MIXTURE   [SHIFT] FINE/DOWN   [+/-] VOLUME   "
                 "[V] MUTE   [T/W] TIP VORTEX/PROPWASH SOUND   [B] AUDIO BUFFER",
                 textLeft, footer.y + 8, 10, cream);
        drawText("[K] AUDIO RATE   [ [ / ] ] MANUAL PITCH   [S/D] STARTER WIND/ENG   [M] ALL MAGNETOS   [1-9] ONE MAGNETO   [U/H] BLOWER/GEAR   [N] SLOW CRANK   "
                 "[P/SPACE] PAUSE   [R] RESET   [A] AVATAR   [ESC] QUIT   MOUSE: DRAG LEVERS, CLICK SWITCHES",
                 textLeft, footer.y + 23, 10, cream);
    }
    if (active) drawDialogs(data, desk);
#ifndef ENGINE_VULKAN_VIEW
    present();
#endif
}

namespace {
    constexpr float schematicLeft = 14;
    constexpr std::array toolboxButtons{
        std::pair{engine_editor::Tool::load, "ADD 60 W LOAD"},
        std::pair{engine_editor::Tool::wire, "CONNECT WIRE"},
        std::pair{engine_editor::Tool::oilCooler, "ADD OIL COOLER"},
        std::pair{engine_editor::Tool::radiator, "ADD RADIATOR"}
    };

    Rectangle schematicToggle(float top, std::size_t group) {
        const int columns = GetScreenWidth() >= 1100 ? 8 : 4;
        const float pitch = (GetScreenWidth() - 2 * schematicLeft) / columns;
        return {schematicLeft + (group % columns) * pitch, top + 8 + (group / columns) * 25, pitch - 5, 22};
    }

    Rectangle toolboxButton(float top, std::size_t i) {
        const float available = GetScreenWidth() - 2 * schematicLeft;
        const float spacing = std::min(151.f, available / 8.3f);
        const float y = schematicToggle(top, view_settings::xrayGroupNames.size() - 1).y + 28;
        if (i < 7) return {schematicLeft + float(i) * spacing, y, spacing - 5, 22};
        const float small = (available - 7 * spacing) / 3;
        return {schematicLeft + 7 * spacing + float(i - 7) * small, y, small - 5, 22};
    }

    Rectangle schematicViewport(float top) {
        const float y = toolboxButton(top, 0).y + 45;
        return {schematicLeft, y, GetScreenWidth() - 2 * schematicLeft,
                std::max(1.0f, GetScreenHeight() - y - 14)};
    }

    // The properties plate overlays the drawing. Leave enough pan range to
    // bring even the rightmost card clear of the plate.
    float schematicPanWidth(Rectangle viewport) {
        return std::max(1.0f, viewport.width - dialogWidth - schematicLeft);
    }

    Rectangle schematicCard(std::array<int, 2> cell, Rectangle viewport, float scrollX, float scrollY) {
        return {viewport.x + cell[0] - scrollX, viewport.y + cell[1] - scrollY,
                engine_schematic::cardWidth, engine_schematic::cardHeight};
    }

    Color schematicColor(xray_colors::RGB rgb) {
        return {static_cast<unsigned char>(255 * rgb[0]), static_cast<unsigned char>(255 * rgb[1]),
                static_cast<unsigned char>(255 * rgb[2]), 255};
    }

    void drawComponentSymbol(engine_components::Symbol symbol, Vector2 centre, Color color,
                             engine_components::Switch contact) {
        using enum engine_components::Symbol;
        const auto at = [&](float x, float y) -> Vector2 { return {centre.x + x, centre.y + y}; };
        const auto line = [&](float x, float y, float toX, float toY) {
            DrawLineEx(at(x, y), at(toX, toY), 1.2f, color);
        };
        const auto circle = [&] { DrawCircleLines(int(centre.x), int(centre.y), 7, color); };
        const auto box = [&](float x, float y, float w, float h) {
            DrawRectangleLinesEx({centre.x + x, centre.y + y, w, h}, 1, color);
        };
        const auto dot = [&](float x, float y) { DrawCircleV(at(x, y), 1.5f, color); };
        const auto arrow = [&](float x, float y, float direction) {
            line(x - 3 * direction, y - 3, x, y);
            line(x, y, x - 3 * direction, y + 3);
        };
        switch (symbol) {
        case governor:
            line(0, -8, 0, 8);
            for (float sign : {-1.f, 1.f}) {
                line(0, -6, sign*6, 0);
                line(sign*6, 0, 0, 5);
                dot(sign*6, 0);
            }
            box(-3, 4, 6, 3);
            break;
        case pump:
            circle();
            DrawTriangleLines(at(-3, -4), at(4, 0), at(-3, 4), color);
            break;
        case valve:
            DrawTriangleLines(at(-7, -5), at(0, 0), at(-7, 5), color);
            DrawTriangleLines(at(7, -5), at(0, 0), at(7, 5), color);
            line(0, 0, 0, -7);
            break;
        case butterfly:
            circle(); line(-5, 4, 5, -4); dot(0, 0);
            break;
        case generator: case motor:
            circle();
            drawText(symbol == generator ? "G" : "M", centre.x, centre.y - 5, 10, color, Align::center);
            break;
        case switchContact:
            DrawCircleV(at(-6, 3), 1.5f, color);
            DrawCircleV(at(6, 3), 1.5f, color);
            line(-6, 3, 6, 3 - 7 * contact.contactLift());
            break;
        case battery:
            line(-5, -6, -5, 6); line(-1, -4, -1, 4);
            line(2, -6, 2, 6); line(6, -4, 6, 4);
            break;
        case reservoir:
            line(-7, -5, -7, 6); line(-7, 6, 7, 6); line(7, 6, 7, -5);
            line(-5, 0, 5, 0);
            break;
        case exchanger:
            box(-7, -6, 14, 12);
            for (float x : {-4.f, 0.f, 4.f}) line(x, -4, x, 4);
            break;
        case cylinder:
            box(-5, -7, 10, 10); box(-4, -2, 8, 3); line(0, 1, 2, 7);
            break;
        case intake: case exhaust: {
            const float direction = symbol == intake ? 1 : -1;
            line(-7, -5, 7, -2); line(-7, 5, 7, 2);
            arrow(3 * direction, 0, direction);
            break;
        }
        case passage:
            line(-7, -2, 0, -2); line(0, -2, 0, 5); line(0, 5, 7, 5);
            line(-7, -6, 4, -6); line(4, -6, 4, 1); line(4, 1, 7, 1);
            break;
        case oilPipe: case coolantPipe: case fuelLine:
            line(-7, -4, 7, -4); line(-7, 4, 7, 4);
            drawText(symbol == oilPipe ? "O" : symbol == coolantPipe ? "C" : "F",
                     centre.x, centre.y - 5, 10, color, Align::center);
            break;
        case crankshaft:
            line(-7, 4, -3, 4); line(-3, 4, -3, -4); line(-3, -4, 3, -4);
            line(3, -4, 3, 4); line(3, 4, 7, 4);
            break;
        case camshaft:
            line(-7, 2, 7, 2); DrawEllipseLines(int(centre.x), int(centre.y), 3, 6, color); dot(0, 2);
            break;
        case propeller:
            line(-6, 6, 6, -6); line(-7, 2, -6, 6); line(7, -2, 6, -6); dot(0, 0);
            break;
        case shaft:
            box(-7, -2, 14, 4); line(-5, -5, -5, 5); line(5, -5, 5, 5);
            break;
        case bearing: case flywheel: case gear: case reductionGear:
            circle();
            DrawCircleLines(int(centre.x), int(centre.y), symbol == flywheel ? 5 : 2, color);
            if (symbol == bearing || symbol == reductionGear) { dot(0, -4); dot(-4, 3); dot(4, 3); }
            if (symbol == gear || symbol == reductionGear) {
                for (int tooth = 0; tooth < 8; ++tooth) {
                    const float a = float(tooth) * PI / 4;
                    line(6 * std::cos(a), 6 * std::sin(a), 8 * std::cos(a), 8 * std::sin(a));
                }
            }
            break;
        case supercharger:
            circle(); line(0, -7, 8, -7); line(0, 0, 4, -2); line(0, 0, -4, -2); line(0, 0, 0, 4);
            break;
        case carburettor:
            box(-7, -6, 14, 12);
            line(-6, -4, 0, -2); line(0, -2, 6, -4); line(-6, 4, 0, 2); line(0, 2, 6, 4);
            break;
        case bus: case junction: case gallery:
            line(-7, 3, 7, 3); line(0, -6, 0, 3); dot(0, 3);
            if (symbol != junction) {
                line(-5, -4, -5, 3); line(5, -4, 5, 3);
                if (symbol == bus) { dot(-5, 3); dot(5, 3); }
                else line(-7, 6, 7, 6);
            }
            break;
        case instruments:
            circle(); line(0, 2, 4, -3); dot(0, 2);
            break;
        case resistor:
            line(-8, 0, -5, 0); line(-5, 0, -3, -4); line(-3, -4, -1, 4);
            line(-1, 4, 1, -4); line(1, -4, 3, 4); line(3, 4, 5, 0); line(5, 0, 8, 0);
            break;
        case wire:
            line(-6, 0, 6, 0); dot(-6, 0); dot(6, 0);
            break;
        case gasVolume:
            DrawEllipseLines(int(centre.x), int(centre.y), 7, 5, color);
            dot(-3, 0); dot(0, -2); dot(3, 1);
            break;
        case none: break;
        }
    }
}

std::vector<GUI::SchematicEdit> GUI::drawing() const {
    const auto it = schematicEdits.find(schematicEngine);
    return it == schematicEdits.end() ? std::vector<SchematicEdit>{} : it->second;
}

void GUI::restoreDrawing(const std::string& name, std::vector<SchematicEdit> edits) {
    schematicEngine = name;
    resetSchematic();
    schematicEdits[name] = std::move(edits);
    schematicLayout.reset();
    propellerDraft.reset();
}

void GUI::resetSchematic() {
    schematicEdits.erase(schematicEngine);
    schematicDragged.reset();
    schematicPanning = false;
    lastCardClick.reset();
    schematicRenamed.reset();
    schematicTool.reset();
    toolStart.reset();
    schematicScrollX = schematicScrollY = 0;
    schematicWidth = 0;
}

void GUI::removeSchematicParts(const std::vector<engine_editor::PartRef>& removed,
                               const std::vector<std::size_t>& vesselInSnapshot) {
    toolStart.reset();
    const auto edits = schematicEdits.find(schematicEngine);
    if (edits == schematicEdits.end()) return;
    auto& entries = edits->second;
    std::erase_if(entries, [&](const auto& edit) {
        return edit.component.part && std::ranges::find(removed, *edit.component.part) != removed.end();
    });
    for (auto& edit : entries) {
        if (auto& part = edit.component.part) {
            part->index -= std::ranges::count_if(removed, [&](auto old) {
                return old.kind == part->kind && old.index < part->index;
            });
            if (part->kind == engine_editor::PartKind::vessel && part->index < vesselInSnapshot.size()) {
                part->index = vesselInSnapshot[part->index];
            }
        }
    }
}

GUI::SchematicEdit& GUI::schematicEditFor(const engine_schematic::Node& component) {
    auto& edits = schematicEdits[schematicEngine];
    const auto edit = std::ranges::find_if(edits, [&](const auto& entry) {
        return entry.component.sameComponent(component);
    });
    return edit != edits.end() ? *edit : edits.emplace_back(SchematicEdit{component, std::nullopt, {}});
}

void GUI::readSchematicInput(EngineControlInput& input) {
    if (!schematicLayout) return;
    using namespace engine_schematic;
    const auto mouse = GetMousePosition();
    const bool clicked = IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
    if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) lastCardClick.reset();
    const auto viewport = schematicViewport(schematicTop);
    if (schematicDragged) {
        const auto i = *schematicDragged;
        const Point position{
            std::max(0, int(std::round(std::clamp(mouse.x, viewport.x, viewport.x + viewport.width)
                                      - viewport.x + schematicScrollX - schematicGrab[0]))),
            std::max(0, int(std::round(std::clamp(mouse.y, viewport.y, viewport.y + viewport.height)
                                      - viewport.y + schematicScrollY - schematicGrab[1])))};
        auto& cards = schematicPlacement.cards;
        const auto& node = schematicGraph.nodes[i];
        if (position != cards[i] && std::ranges::none_of(cards, [&](const auto& other) {
                return &other != &cards[i] && other && cardsOverlap(position, *other);
            }) && std::ranges::none_of(schematicEdits[schematicEngine], [&](const auto& edit) {
                return edit.position && !edit.component.sameComponent(node) && cardsOverlap(position, *edit.position);
            })) {
            lastCardClick.reset();
            if (!std::exchange(movingCard, true)) input.drawingBefore = drawing();
            cards[i] = position;
            schematicPlacement.include(position);
            schematicEditFor(node).position = position;
        }
        SetMouseCursor(MOUSE_CURSOR_RESIZE_ALL);
        return;
    }
    if (clicked) {
        for (std::size_t i = 7; i <= 9; ++i) {
            if (!CheckCollisionPointRec(mouse, toolboxButton(schematicTop, i))) continue;
            if (i == 7) input.deleteSelection = true;
            if (i == 8 && canUndo) input.historyStep = -1;
            if (i == 9 && canRedo) input.historyStep = 1;
            return;
        }
        if (CheckCollisionPointRec(mouse, toolboxButton(schematicTop, 4))) {
            propellerDraft = shownPropeller;
            draftRatio = shownRatio;
            draftHubX = shownHubX;
            draftGovernorMaximum_rpm = shownGauges.governorMaximum_rpm;
            lastCardClick.reset();
            schematicTool.reset();
            toolStart.reset();
            return;
        }
        input.saveEngine = CheckCollisionPointRec(mouse, toolboxButton(schematicTop, 5));
        input.loadEngine = CheckCollisionPointRec(mouse, toolboxButton(schematicTop, 6));
        input.inspectEngine = input.loadEngine && (IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT));
        if (input.saveEngine || input.loadEngine) return;
        for (std::size_t i = 0; i < toolboxButtons.size(); ++i) {
            if (!CheckCollisionPointRec(mouse, toolboxButton(schematicTop, i))) continue;
            const auto tool = toolboxButtons[i].first;
            toolStart.reset();
            if (tool == engine_editor::Tool::load) {
                input.toolboxEdit = engine_editor::ToolboxEdit{tool};
                schematicTool.reset();
            } else if (tool == schematicTool) {
                schematicTool.reset();
            } else {
                schematicTool = tool;
            }
            return;
        }
        for (std::size_t g = 0; g < view_settings::xrayGroupNames.size(); ++g) {
            if (CheckCollisionPointRec(mouse, schematicToggle(schematicTop, g))) {
                auto settings = input.viewSettings.value_or(*shownSettings);
                auto& visible = settings.xrayGroups[view_settings::XRayGroup(g)];
                visible = !visible;
                input.switchClicked = true;
                input.viewSettings = settings;
                SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
                return;
            }
        }
    }
    if (!schematicPanning && !CheckCollisionPointRec(mouse, viewport)) return;
    if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
        schematicPanning = true;
        SetMouseCursor(MOUSE_CURSOR_RESIZE_ALL);
        return;
    }
    const float wheel = GetMouseWheelMove();
    const bool sideways = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    const auto drag = schematicPanning ? GetMouseDelta() : Vector2{};
    schematicScrollX = std::clamp(schematicScrollX - drag.x - (sideways ? 70 * wheel : 0), 0.0f,
                                  std::max(0.0f, schematicPlacement.width - schematicPanWidth(viewport)));
    schematicScrollY = std::clamp(schematicScrollY - drag.y - (!sideways ? 70 * wheel : 0), 0.0f,
                                  std::max(0.0f, schematicPlacement.height - viewport.height));
    if (schematicPanning) {
        SetMouseCursor(MOUSE_CURSOR_RESIZE_ALL);
        return;
    }
    for (std::size_t i = schematicPlacement.cards.size(); i-- > 0;) {
        const auto& cell = schematicPlacement.cards[i];
        if (!cell) continue;
        const auto card = schematicCard(*cell, viewport, schematicScrollX, schematicScrollY);
        if (!CheckCollisionPointRec(mouse, card)) continue;
        const auto& node = schematicGraph.nodes[i];
        SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
        if (clicked && schematicTool) {
            using enum engine_editor::Tool;
            const bool wireMode = *schematicTool == wire;
            const auto group = *schematicTool == radiator ? Group::coolant : Group::oil;
            if (node.part && (wireMode ? node.part->kind == PartKind::electricDevice
                                   : node.part->kind == PartKind::pipe && node.group == group)) {
                const auto key = engine_editor::keyOf(*schematicLayout, *node.part);
                const auto pin = mouse.x < card.x + 0.5f * card.width ? DevicePin::a : DevicePin::b;
                if (!toolStart) {
                    toolStart = key;
                    toolStartPin = pin;
                } else if (*toolStart != key) {
                    input.toolboxEdit = engine_editor::ToolboxEdit{*schematicTool, *toolStart, key, toolStartPin, pin};
                    schematicTool.reset();
                    toolStart.reset();
                }
            }
            return;
        }
        if (!clicked) return;
        const auto now = std::chrono::steady_clock::now();
        if (lastCardClick == i && now - lastClickTime < std::chrono::milliseconds(420)
                && std::hypot(mouse.x - lastClickPosition[0], mouse.y - lastClickPosition[1]) <= 6) {
            lastCardClick.reset();
            const auto& label = schematicEditFor(node).label;
            schematicNameDraft = label.empty() ? node.label : label;
            schematicNameSelected = true;
            schematicRenamed = i;
            SetExitKey(KEY_NULL);
        } else {
            lastClickTime = now;
            movingCard = false;
            lastCardClick = schematicDragged = i;
            lastClickPosition = {mouse.x, mouse.y};
            schematicGrab = {mouse.x - card.x, mouse.y - card.y};
        }
        input.schematicSelection = node.part.value_or(PartRef{});
        return;
    }
    SetMouseCursor(MOUSE_CURSOR_DEFAULT);
    if (clicked) lastCardClick.reset();
    if (clicked && !schematicTool) input.schematicSelection = engine_editor::PartRef{};
}

namespace {
    // All coordinates are on the 1280 x 800 drawing surface.
    constexpr std::array spinnerNames{"OGIVE", "ROUNDED", "TAPERED", "NONE"};
    Rectangle propControl(int row, bool next) {
        return {next ? 1186.f : 872.f, 194.f + 66 * row, 46, 34};
    }
    constexpr Rectangle drawingSize{572, 122, 256, 34};
    constexpr Rectangle woodMount{895, 584, 314, 35};
    Rectangle materialControl(bool next) { return {next ? 787.f : 605.f, 696, 42, 34}; }
    Rectangle shaftControl(bool next) { return {next ? 1186.f : 872.f, 711, 46, 34}; }
    Rectangle propAction(bool apply) { return {apply ? 1060.f : 872.f, 641, 172, 40}; }
}

void GUI::readPropellerPage(EngineControlInput& input) {
    auto& p = *propellerDraft;
    const auto hit = [&](Rectangle rect) {
        if (!CheckCollisionPointRec(GetMousePosition(), rect)) return false;
        SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
        return IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
    };
    const auto plan = prop_drawing::get(p.bladeType);
    if (p.material == BladeMaterial::wood && !p.variablePitch && hit(woodMount)) {
        p.socketedWood = !p.socketedWood;
        input.switchClicked = true;
        return;
    }
    if (!plan.stations.empty() && hit(drawingSize)) {
        const float full = plan.diameter * .0254f;
        // A second click restores the fitted size before applying.
        p.diameter_m = std::abs(p.diameter_m-full) < .00001f && shownPropeller ? shownPropeller->diameter_m : full;
        input.switchClicked = true;
        return;
    }
    for (bool next : {false, true}) {
        if (hit(shaftControl(next))) {
            const bool fine = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            draftHubX = std::clamp(draftHubX + (next ? 1 : -1)*(fine ? .005f : .05f),
                                   shaftStart+.03f,shaftStart+3.f);
            input.switchClicked = true;
            return;
        }
        if (hit(materialControl(next))) {
            constexpr int count = int(materialNames.size());
            p.material = BladeMaterial((int(p.material) + (next ? 1 : count-1)) % count);
            input.switchClicked = true;
            return;
        }
    }
    input.fitToBoat = p.bladeType == BladeType::marine && independentIgnition && hit(drawingSize);
    if (input.fitToBoat || hit(propAction(true))) {
        input.appliedHubX_m = draftHubX;
        input.applyPropeller = p;
        input.appliedRatio = draftRatio;
        input.appliedGovernorMaximum_rpm = draftGovernorMaximum_rpm;
        propellerDraft.reset();
        return;
    }
    if (hit(propAction(false))) {
        propellerDraft.reset();
        return;
    }
    for (int row = 0; row < (p.variablePitch ? 7 : 6); ++row) {
        const int step = hit(propControl(row, false)) ? -1 : hit(propControl(row, true)) ? 1 : 0;
        if (!step) continue;
        switch (row) {
        case 0: p.bladeCount = unsigned(std::clamp(int(p.bladeCount) + step, 2, 8)); break;
        case 1: {
            constexpr int count = int(bladeNames.size());
            const auto next = BladeType((int(p.bladeType) + step + count) % count);
            if (p.bladeType == BladeType::marine && shownPropeller) {
                p = *shownPropeller;
                draftHubX = shownHubX;
                if (p.bladeType == BladeType::marine) {
                    p.material = BladeMaterial::aluminium;
                    p.diameter_m = .56f;
                }
            }
            if (next == BladeType::marine) draftHubX = std::max(shaftStart+.03f,1.86f);
            p.selectBlade(next);
            break;
        }
        case 2: {
            const float angle = std::clamp(p.designAngle75_rad() + step * .5f * p.pitchControl.degree,
                                           p.pitchControl.minimumAngle_rad, p.pitchControl.maximumAngle_rad);
            p.pitchToDiameter = p.pitchRatioAt75(angle);
            break;
        }
        case 3: p.variablePitch = !p.variablePitch; break;
        case 4: {
            constexpr int count = int(spinnerNames.size());
            p.spinner = SpinnerShape((int(p.spinner) + step + count) % count);
            break;
        }
        case 5: draftRatio = std::clamp(draftRatio + step * .05f, 1.f, 4.f); break;
        case 6: {
            const bool fine = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            draftGovernorMaximum_rpm = std::max(shownGauges.tachometerGreenFrom_rpm,
                                                draftGovernorMaximum_rpm + step * (fine ? 10.f : 100.f));
            break;
        }
        }
        input.switchClicked = true;
        return;
    }
}

void GUI::drawPropellerPage() const {
    const auto& p = *propellerDraft;
    constexpr float pi = std::numbers::pi_v<float>;
    constexpr Vector2 hub{328, 416};
    constexpr float radius = 263;
    const Color ink = blueprintInk, guide = Fade(ink, .48f);
    drawText("PROPELLER  /  FRONT ELEVATION", 46, 115, 18, ink);
    DrawCircleLines(int(hub.x), int(hub.y), radius, guide);
    DrawLineEx({hub.x - radius - 15, hub.y}, {hub.x + radius + 15, hub.y}, 1, guide);
    DrawLineEx({hub.x, hub.y - radius - 15}, {hub.x, hub.y + radius + 15}, 1, guide);
    const auto mount = p.hubGeometry();
    const float barrel = radius * mount.outerRadius(p.spinner);
    for (unsigned i = 0; i < p.bladeCount; ++i) {
        const float a = 2*pi*i / p.bladeCount;
        const auto point = [&](float r, float w) {
            return Vector2{hub.x + radius * (r*std::sin(a) + w*std::cos(a)),
                           hub.y - radius * (r*std::cos(a) - w*std::sin(a))};
        };
        Vector2 left = point(mount.rootStation(), -mount.rootRadius());
        Vector2 right = point(mount.rootStation(), mount.rootRadius());
        for (float side : {-1.f, 1.f}) {
            DrawLineEx(point(mount.drumRadius*.7f, side*mount.rootRadius()),
                       point(mount.rootStation(), side*mount.rootRadius()), 2, ink);
        }
        if (!mount.integralWood)
            DrawLineEx(point(mount.rootStation(), -mount.bore), point(mount.rootStation(), mount.bore), 3, ink);
        const auto spans = bladeSpans(p.bladeType);
        for (std::size_t k = 1; k < spans.size(); ++k) {
            const float r = k == 1 ? std::min(mount.shoulderStation(),spans[2]-.003f) : spans[k];
            const auto s = bladeSection(p.bladeType, r);
            const float twist = bladeAngle(s, p.pitchToDiameter);
            const float w = s.chordFraction * p.chordScale * std::cos(twist);
            const auto l = point(r, -s.axis*w), h = point(r, (1-s.axis)*w);
            DrawLineEx(left, l, 2, ink);
            DrawLineEx(right, h, 2, ink);
            DrawLineEx(l, h, 1, guide);
            left = l;
            right = h;
        }
        DrawLineEx(left, right, 2, ink);
    }
    DrawCircleV(hub, barrel, blueprintPaper);
    DrawCircleLines(int(hub.x), int(hub.y), barrel, ink);
    const bool bare = p.spinner == SpinnerShape::none;
    const auto profile = mount.bareProfile();
    const auto ring = [&](float fraction) { DrawCircleLines(int(hub.x), int(hub.y), fraction*barrel, ink); };
    const auto bolts = [&](int count, float circle, float size) {
        for (int i = 0; i < count; ++i) {
            const float a = 2*pi*i / count;
            DrawCircleV({hub.x + barrel*circle*std::cos(a), hub.y + barrel*circle*std::sin(a)}, size*barrel, ink);
        }
    };
    if (bare || mount.integralWood) {
        ring(profile.front().radius);
        bolts(mount.boltCount(), mount.boltCircle(), .082f);
    }
    if (bare) {
        ring(profile[1].radius);
        ring(profile.back().radius);
        if (p.variablePitch) {
            ring(.18f);
            bolts(6, .34f, .048f);
        } else {
            const auto corner = [&](int i) {
                const float a = 2*pi*i/6, r = profile[2].radius*barrel;
                return Vector2{hub.x + r*std::cos(a), hub.y + r*std::sin(a)};
            };
            for (int i = 0; i < 6; ++i) DrawLineEx(corner(i), corner(i+1), 1, ink);
        }
    } else ring(.32f);
    const auto plan = prop_drawing::get(p.bladeType);
    if (!plan.stations.empty()) {
        const float full = plan.diameter * .0254f;
        const bool actual = std::abs(p.diameter_m-full) < .00001f;
        drawDialogButton(drawingSize, actual ? (shownPropeller && std::abs(shownPropeller->diameter_m-full) >= .00001f
            ? "RESTORE FITTED SIZE" : "DRAWING SIZE  1:1") : "USE DRAWING DIAMETER", false, false);
        drawText(format("SOURCE %.0f IN   /   SCALE %.3f   /   %s", plan.diameter, p.diameter_m/full,
                        p.material == plan.material ? "ORIGINAL MATERIAL" : "CUSTOM MATERIAL"),
                 hub.x, 751, 12, ink, Align::center);
    }
    DrawLineEx({65, 710}, {591, 710}, 1, ink);
    for (float x : {65.f, 591.f}) DrawLineEx({x, 699}, {x, 721}, 2, ink);
    drawText(format("D = %.0f MM", 1000*p.diameter_m), hub.x, 723, 16, ink, Align::center);

    const char* title = bare ? (p.variablePitch ? "PITCH CYLINDER" : "FIXED MOUNT")
                             : (mount.integralWood ? "CENTRE CAP" : "SPINNER / PROFILE");
    drawText(title, 718, 198, 15, ink, Align::center);
    DrawLineEx({621, 308}, {814, 308}, 1, guide);
    if (bare) {
        // Side elevation of the same stepped hub used by the workshop mesh.
        const float body = (mount.rear + mount.halfWidth) / mount.drumRadius;
        const float scale = std::min(82.f, 170.f / (body + profile.back().end));
        const float face = 718 + .5f*scale*(body - profile.back().end);
        const auto band = [&](float from, float to, float r) {
            const float x = face + scale*from, end = face + scale*to;
            for (float side : {-1.f, 1.f}) {
                const float y = 308 + side*r*scale;
                DrawLineEx({x, y}, {end, y}, 2, ink);
            }
            DrawLineEx({x, 308-r*scale}, {x, 308+r*scale}, 2, ink);
            DrawLineEx({end, 308-r*scale}, {end, 308+r*scale}, 2, ink);
        };
        band(-body, 0, 1);
        float start = 0;
        for (const auto& step : profile) {
            band(start, step.end, step.radius);
            start = step.end;
        }
    } else {
        const auto nose = spinnerProfile(p.spinner);
        constexpr float scale = 82;
        const float skirt = mount.integralWood ? 0.f : scale*2*mount.halfWidth/mount.radius;
        const float fit = std::min(1.f, 182.f / (skirt + scale*nose.aspect));
        const float start = 718 + .5f*fit*(skirt - scale*nose.aspect);
        const float rear = start - skirt*fit;
        const float r = scale*fit;
        DrawLineEx({rear, 308-r}, {rear, 308+r}, 1, guide);
        if (!mount.integralWood) {
            // Side view looking along a blade: the skirt slides over the root from the front.
            const float centre = (start+rear)*.5f, slot = r*mount.bore/mount.radius;
            for (float side : {-1.f, 1.f}) {
                DrawLineEx({rear, 308+side*r}, {start, 308+side*r}, 2, ink);
                DrawLineEx({rear, 308+side*r}, {rear, 308+side*slot}, 2, ink);
                DrawLineEx({rear, 308+side*slot}, {centre, 308+side*slot}, 2, ink);
            }
            Vector2 previous{centre, 308-slot};
            for (int i = 1; i <= 20; ++i) {
                const float a = pi*(i/20.f - .5f);
                const Vector2 next{centre + slot*std::cos(a), 308 + slot*std::sin(a)};
                DrawLineEx(previous, next, 2, ink);
                previous = next;
            }
        }
        for (float side : {-1.f, 1.f}) {
            Vector2 last{start, 308 + side*r};
            for (int i = 1; i <= 48; ++i) {
                const float t = i / 48.f;
                const Vector2 next{start + r*nose.aspect*t, 308 + side*r*nose.radius(t)};
                DrawLineEx(last, next, 2, ink);
                last = next;
            }
        }
    }
    const float beta = p.designAngle75_rad();
    drawText("SECTION / 75% R", 718, 470, 15, ink, Align::center);
    DrawLineEx({609, 563}, {818, 563}, 1, guide);
    const auto section = bladeSection(p.bladeType, .75f);
    for (float side : {-1.f, 1.f}) {
        Vector2 last{};
        for (int i = 0; i <= 40; ++i) {
            const float t = i / 40.f;
            const auto [camber, half, shift] = bladeProfile(section, t);
            const float x = 186*(t - .5f + side*shift);
            const float y = -186 * (camber + side * half);
            const Vector2 next{715 + x*std::cos(beta) - y*std::sin(beta), 563 - x*std::sin(beta) - y*std::cos(beta)};
            if (i) DrawLineEx(last, next, 2, ink);
            last = next;
        }
    }
    drawText(format("%.1f DEG", beta * 180/pi), 718, 647, 16, ink, Align::center);

    const auto blades = p.bladeMass();
    drawText("BLADE MATERIAL", 718, 675, 13, ink, Align::center);
    drawText(materialNames[int(p.material)], 718, 705, 16, ink, Align::center);
    for (bool next : {false, true}) drawSideArrowButton(materialControl(next), next, false);
    drawText(format("BLADES   %.3f KG   /   %.4f KG M^2", blades.mass_kg, blades.polar_kgm2),
             718, 740, 13, ink, Align::center);

    if (p.bladeType == BladeType::marine) {
        if (independentIgnition) drawDialogButton(drawingSize,"APPLY & FIT TO BOAT",true,false);
        else drawText("NEEDS INDEPENDENT IGNITION",700,132,13,ink,Align::center);
    }
    drawPlate({848, 122, 408, 640});
    drawText("DRIVESHAFT   /   SHIFT: 5 MM",1052,696,12,dimCream,Align::center);
    drawText(format("%.0f MM",1000*(draftHubX-shaftStart)),1052,719,18,cream,Align::center);
    for (bool next : {false,true}) drawSideArrowButton(shaftControl(next),next,false);
    drawText("PROPELLER DESIGN", 1052, 142, 20, cream, Align::center);
    constexpr std::array labels{"BLADE COUNT", "BLADE TYPE", "DESIGN PITCH", "HUB CONTROL", "SPINNER SHAPE",
                                "REDUCTION / CRANK : PROP", "GOVERNOR MAX / CRANK RPM"};
    const std::array<std::string, 7> values{std::to_string(p.bladeCount), bladeNames[int(p.bladeType)],
        format("%.0f MM", 1000*p.diameter_m*p.pitchToDiameter), p.variablePitch ? "VARIABLE" : "FIXED", spinnerNames[int(p.spinner)],
        format("%.3f : 1", draftRatio), format("%.0f RPM", draftGovernorMaximum_rpm)};
    for (int row = 0; row < (p.variablePitch ? 7 : 6); ++row) {
        const auto y = propControl(row, false).y;
        drawText(labels[row], 1052, y-18, 12, dimCream, Align::center);
        drawText(values[row].c_str(), 1052, y+7, 18, cream, Align::center);
        for (bool next : {false, true}) drawSideArrowButton(propControl(row, next), next, false);
    }
    if (!p.variablePitch && p.material == BladeMaterial::wood)
        drawDialogButton(woodMount, p.socketedWood ? "MOUNT: SEPARATE SOCKETS" : "MOUNT: INTEGRAL BOSS", false, false);
    else if (!p.variablePitch) drawText("FIXED HUB / NO GOVERNOR", 1052, 590, 12, dimCream, Align::center);
    drawDialogButton(propAction(false), "CANCEL / BACK", false, false);
    drawDialogButton(propAction(true), "APPLY & RETURN", true, false);
}

void GUI::drawSchematic(const EngineDashboardData& data, float top) {
    using namespace engine_schematic;
    const auto& scene = *data.schematicScene;
    const auto& groups = data.viewSettings->xrayGroups;
    schematicTop = top;
    const bool engineChanged = !schematicLayout || data.engineName != schematicEngine;
    const bool rebuilt = engineChanged || scene.layout != schematicLayout;
    if (rebuilt) {
        schematicDragged.reset();
        lastCardClick.reset();
        if (schematicRenamed) {
            schematicRenamed.reset();
            SetExitKey(KEY_ESCAPE);
        }
        schematicGraph = makeGraph(scene);
        schematicLayout = scene.layout;
        schematicEngine = data.engineName;
        if (engineChanged) {
            schematicScrollX = schematicScrollY = 0;
            schematicTool.reset();
            toolStart.reset();
        }
    }
    if (rebuilt || scene.time_s < schematicTime) {
        schematicPhase.assign(schematicGraph.links.size(), 0);
        schematicTime = scene.time_s;
    }
    const double dt = scene.time_s - schematicTime;
    schematicTime = scene.time_s;
    for (std::size_t i = 0; i < schematicGraph.links.size(); ++i) {
        const auto& link = schematicGraph.links[i];
        const double distance = displacement(scene, link, dt);
        const bool integrated = link.signal == Signal::liquidFirst || link.signal == Signal::liquidLast
                             || link.signal == Signal::wire || link.signal == Signal::governorFeed
                             || link.signal == Signal::pitchRam;
        schematicPhase[i] = std::fmod((integrated ? schematicPhase[i] : 0) + distance, 1.0);
    }
    for (std::size_t g = 0; g < view_settings::xrayGroupNames.size(); ++g) {
        const auto rect = schematicToggle(top, g);
        drawDialogButton(rect, view_settings::xrayGroupNames[g], groups[Group(g)], false);
    }
    for (std::size_t i = 0; i < toolboxButtons.size(); ++i) {
        drawDialogButton(toolboxButton(top, i), toolboxButtons[i].second, schematicTool == toolboxButtons[i].first, false);
    }
    drawDialogButton(toolboxButton(top, 4), "PROPELLER", false, false);
    drawDialogButton(toolboxButton(top, 5), "SAVE ENGINE", false, false);
    drawDialogButton(toolboxButton(top, 6), "LOAD ENGINE", false, false);
    drawDialogButton(toolboxButton(top, 7), "DELETE", false, false);
    drawDialogButton(toolboxButton(top, 8), "UNDO", canUndo, false);
    drawDialogButton(toolboxButton(top, 9), "REDO", canRedo, false);
    const auto viewport = schematicViewport(top);
    const bool wireTool = schematicTool == engine_editor::Tool::wire;
    drawText(schematicRenamed ? "RENAME  |  ENTER TO SAVE  |  ESC TO CANCEL  |  BLANK RESTORES DEFAULT"
             : schematicTool ? (wireTool ? (toolStart ? "SECOND DEVICE: LEFT SIDE = PIN A, RIGHT SIDE = PIN B"
                                                       : "FIRST DEVICE: LEFT SIDE = PIN A, RIGHT SIDE = PIN B")
                                        : (toolStart ? "SELECT THE SECOND PIPE TAP" : "SELECT THE FIRST PIPE TAP"))
                             : "DRAG TO MOVE  |  DOUBLE LEFT-CLICK TO RENAME  |  RIGHT-DRAG OR SCROLL TO PAN",
             viewport.x + 4, viewport.y - 17, 10, dimCream);
    const bool rearranged = rebuilt || schematicGroups.visible != groups.visible || schematicWidth != int(viewport.width);
    const auto& edits = schematicEdits[schematicEngine];
    std::vector<const SchematicEdit*> overrides;
    overrides.reserve(schematicGraph.nodes.size());
    for (const auto& node : schematicGraph.nodes) {
        const auto edit = std::ranges::find_if(edits, [&](const auto& entry) { return entry.component.sameComponent(node); });
        overrides.push_back(edit == edits.end() ? nullptr : &*edit);
    }
    if (rearranged) {
        schematicGroups = groups;
        schematicWidth = int(viewport.width);
        schematicPlacement = place(schematicGraph, groups, schematicWidth);
        auto& cards = schematicPlacement.cards;
        std::vector<Point> pinned;
        for (std::size_t i = 0; i < cards.size(); ++i) {
            if (cards[i] && overrides[i] && overrides[i]->position) {
                cards[i] = overrides[i]->position;
                pinned.push_back(*cards[i]);
                schematicPlacement.include(*cards[i]);
            }
        }
        if (schematicDragged && !cards[*schematicDragged]) schematicDragged.reset();
        for (std::size_t i = 0; i < cards.size(); ++i) {
            if (!cards[i] || (overrides[i] && overrides[i]->position)) continue;
            auto& card = *cards[i];
            if (std::ranges::any_of(pinned, [&](Point other) { return cardsOverlap(card, other); })) {
                // Stay clear of the settled force layout as well as previously shifted cards.
                for (;;) {
                    const auto blocker = std::ranges::find_if(cards, [&](const auto& other) {
                        return &other != &cards[i] && other && cardsOverlap(card, *other);
                    });
                    if (blocker == cards.end()) break;
                    card[1] = (**blocker)[1] + cardHeight + 8;
                }
                schematicPlacement.include(card);
            }
        }
    }
    // A force-directed drawing can have a large empty upper-left corner.
    // Open a new sheet on its first visible component, not on blank paper.
    if (engineChanged && !data.editorSelection) {
        for (const auto& cell : schematicPlacement.cards) {
            if (!cell) continue;
            schematicScrollX = (*cell)[0] - .5f * (schematicPanWidth(viewport) - cardWidth);
            schematicScrollY = (*cell)[1] - .5f * (viewport.height - cardHeight);
            break;
        }
    }
    if (!schematicDragged && (rearranged || data.editorSelection != schematicShownSelection) && data.editorSelection) {
        for (std::size_t i = 0; i < schematicGraph.nodes.size(); ++i) {
            const auto& cell = schematicPlacement.cards[i];
            if (cell && schematicGraph.nodes[i].part == data.editorSelection) {
                const auto y = float((*cell)[1]);
                const auto x = float((*cell)[0]);
                if (y < schematicScrollY || y + cardHeight > schematicScrollY + viewport.height) {
                    schematicScrollY = y - (viewport.height - cardHeight) * 0.5f;
                }
                if (x < schematicScrollX || x + cardWidth > schematicScrollX + schematicPanWidth(viewport)) {
                    schematicScrollX = x - (schematicPanWidth(viewport) - cardWidth) * 0.5f;
                }
                break;
            }
        }
    }
    schematicShownSelection = data.editorSelection;
    const float maxScroll = std::max(0.0f, schematicPlacement.height - viewport.height);
    const float maxSide = std::max(0.0f, schematicPlacement.width - schematicPanWidth(viewport));
    schematicScrollY = std::clamp(schematicScrollY, 0.0f, maxScroll);
    schematicScrollX = std::clamp(schematicScrollX, 0.0f, maxSide);
    const auto& cards = schematicPlacement.cards;
    BeginScissorMode(int(viewport.x), int(viewport.y), int(viewport.width), int(viewport.height));
    if (schematicPlacement.height == 0) {
        drawText("NO SUBSYSTEMS VISIBLE", viewport.x + 14, viewport.y + 16, 12, dimCream);
    }
    const auto selected = [&](std::size_t id) {
        return data.editorSelection && schematicGraph.nodes[id].part == data.editorSelection;
    };
    const auto toolSource = toolStart ? engine_editor::resolve(*schematicLayout, *toolStart) : std::nullopt;
    const Vector2 origin{viewport.x - schematicScrollX, viewport.y - schematicScrollY};
    for (int pass = 0; pass < 2; ++pass) {
        for (std::size_t i = 0; i < schematicGraph.links.size(); ++i) {
            const auto& link = schematicGraph.links[i];
            if (!visible(link, schematicGraph, groups)) continue;
            const bool highlighted = selected(link.from) || selected(link.to);
            if (highlighted != (pass == 1)) continue;
            const auto route = connectorRoute(*cards[link.from], *cards[link.to]);
            const auto screen = [&](Point p) -> Vector2 { return {origin.x + p[0], origin.y + p[1]}; };
            const auto from = screen(route.front()), to = screen(route.back());
            constexpr float pad = 5;
            if (std::min(from.x, to.x) > viewport.x + viewport.width + pad || std::max(from.x, to.x) < viewport.x - pad
                || std::min(from.y, to.y) > viewport.y + viewport.height + pad || std::max(from.y, to.y) < viewport.y - pad) continue;
            const auto& source = schematicGraph.nodes[link.from];
            const auto& target = schematicGraph.nodes[link.to];
            const auto part = link.signal == Signal::wire ? std::optional{PartRef{PartKind::wire, link.index}}
                : source.group == link.group || (source.part && source.part->kind == PartKind::cylinder)
                    ? source.part : target.part;
            const auto tint = color(scene, link.group, part);
            const auto line = highlighted ? lampAmber : blueprintInk;
            const auto marker = schematicColor(link.group == Group::fuel ? xray_colors::fuelMarker
                : xray_colors::mix(tint, {1, 1, 1}, 0.53f));
            const float thickness = highlighted ? 6.0f : 4.0f;
            const auto lengthOf = [&](std::size_t s) {
                return float(std::abs(route[s + 1][0] - route[s][0]) + std::abs(route[s + 1][1] - route[s][1]));
            };
            const float length = lengthOf(0) + lengthOf(1) + lengthOf(2);
            if (length <= 0) continue;
            const float spacing = length / std::max(1.0f, std::ceil(length / 78));
            const float phase = float(schematicPhase[i] - std::floor(schematicPhase[i]));
            for (std::size_t s = 1; s + 1 < route.size(); ++s) {
                if (route[s] != route[s - 1] && route[s] != route[s + 1]) {
                    DrawCircleV(screen(route[s]), thickness / 2, line);
                }
            }
            float start = 0;
            for (std::size_t s = 0; s + 1 < route.size(); ++s) {
                const float run = lengthOf(s);
                if (run == 0) continue;
                const auto a = screen(route[s]), b = screen(route[s + 1]);
                DrawLineEx(a, b, thickness, line);
                if (link.signal != Signal::none) {
                    const float halfBand = std::min(1.75f, spacing * 0.18f);
                    const float first = (std::ceil((start - halfBand) / spacing - phase) + phase) * spacing - start;
                    for (float d = first; d - halfBand < run; d += spacing) {
                        const float lo = std::max(0.0f, d - halfBand), hi = std::min(run, d + halfBand);
                        if (hi > lo) {
                            DrawLineEx(Vector2Lerp(a, b, lo / run), Vector2Lerp(a, b, hi / run), thickness + 3, marker);
                        }
                    }
                }
                start += run;
            }
        }
    }
    for (std::size_t i = 0; i < cards.size(); ++i) {
        if (!cards[i]) continue;
        const auto card = schematicCard(*cards[i], viewport, schematicScrollX, schematicScrollY);
        if (!CheckCollisionRecs(card, viewport)) continue;
        const auto& n = schematicGraph.nodes[i];
        const auto tint = color(scene, n.group, n.part);
        DrawRectangleRec(card, schematicColor(xray_colors::mix({0.09f, 0.22f, 0.40f}, tint, 0.14f)));
        const bool editing = schematicRenamed == i;
        const bool highlighted = selected(i) || editing || (toolSource && n.part == toolSource);
        DrawRectangleLinesEx(card, highlighted ? 2.0f : 1.0f, highlighted ? lampAmber : blueprintInk);
        if (wireTool && n.part && n.part->kind == PartKind::electricDevice && !editing) {
            DrawLine(int(card.x + card.width / 2), int(card.y + 3), int(card.x + card.width / 2),
                     int(card.y + card.height - 3), schematicColor(tint));
            const auto& label = overrides[i] && !overrides[i]->label.empty() ? overrides[i]->label : n.label;
            drawTextFitted10(label, card.x + card.width / 2, card.y + 3, card.width - 8, cream, Align::center);
            drawText("A", card.x + 24, card.y + 15, 10, highlighted && toolStartPin == DevicePin::a ? lampAmber : cream);
            drawText("B", card.x + card.width - 24, card.y + 15, 10,
                     highlighted && toolStartPin == DevicePin::b ? lampAmber : cream);
            continue;
        }
        const bool hasSymbol = n.symbol != engine_components::Symbol::none;
        if (hasSymbol) drawComponentSymbol(n.symbol, {card.x + 13, card.y + card.height / 2}, cream,
            scene.electrics ? scene.electrics->groundPower : engine_components::Switch{});
        const float inset = hasSymbol ? 23.0f : 4.0f;
        if (editing) {
            auto tail = schematicNameSelected ? schematicNameDraft : schematicNameDraft + "|";
            while (textWidth(tail.c_str(), 10) > card.width - inset - 4 && tail.size() > 1) tail.erase(0, 1);
            const float y = card.y + (card.height - 10) / 2;
            if (schematicNameSelected) {
                DrawRectangleRec({card.x + inset, y - 1, textWidth(tail.c_str(), 10), 12}, lampAmber);
            }
            drawText(tail.c_str(), card.x + inset, y, 10, schematicNameSelected ? BLACK : lampAmber);
        } else {
            const auto& label = overrides[i] && !overrides[i]->label.empty() ? overrides[i]->label : n.label;
            drawFitted(label.c_str(), card.x + (inset + card.width - 4) / 2, card.y + card.height / 2,
                       card.width - inset - 4, n.part ? cream : dimCream, Align::center);
        }
    }
    EndScissorMode();
    if (maxScroll > 0) {
        const float thumb = std::max(10.0f, viewport.height * viewport.height / schematicPlacement.height);
        DrawRectangleRec({viewport.x + viewport.width - 4, viewport.y + (viewport.height - thumb) * schematicScrollY / maxScroll,
                          3, thumb}, brassDark);
    }
    if (maxSide > 0) {
        const float thumb = std::max(10.0f, viewport.width * schematicPanWidth(viewport) / schematicPlacement.width);
        DrawRectangleRec({viewport.x + (viewport.width - thumb) * schematicScrollX / maxSide,
                          viewport.y + viewport.height - 4, thumb, 3}, brassDark);
    }
}

void GUI::drawPlots(float x, float y, float width, float height, const EngineDashboardData& data) const {
    const auto series = [&](float HistoryPoint::*member, Color color, const char* label) {
        Series s{{}, color, label};
        s.values.reserve(history.size());
        for (const auto& point : history) {
            s.values.push_back({float(point.time_s - (data.simulatedTime_s - historyWindow_s)), point.*member});
        }
        return s;
    };
    const int screenCount = data.engineBlockPose ? plotScreenCount : plotScreenCount - 1;
    const float screenHeight = (height - float(screenCount - 1) * plotScreenGap) / float(screenCount);
    float top = y;
    const auto nextArea = [&] {
        const Rectangle area{x, top, width, screenHeight};
        top += screenHeight + plotScreenGap;
        return area;
    };
    const double now_s = data.simulatedTime_s;
    {
        const auto crank = series(&HistoryPoint::crankshaftRPM, blueInk, "ENGINE");
        const auto prop = series(&HistoryPoint::propellerRPM, redInk, "PROP");
        drawChart(nextArea(), "SPEED RPM", now_s, 0, data.ranges.tachometerMaximum_rpm * 0.8f, {&crank, &prop});
    }
    {
        const auto pressure = series(&HistoryPoint::manifoldPressure_kPa, blueInk, "MANIFOLD");
        drawChart(nextArea(), "PRESSURE KPA", now_s, 0, 120, {&pressure});
    }
    {
        const auto power = series(&HistoryPoint::power_kW, blueInk, "POWER KW");
        const auto fuel = series(&HistoryPoint::fuelFlow_kg_h, redInk, "FUEL KG/H");
        drawChart(nextArea(), "OUTPUT", now_s, 0,
                  std::max(data.ranges.powerMaximum_kW, data.ranges.fuelFlowMaximum_kg_h) / 2, {&power, &fuel});
    }
    {
        const auto exhaust = series(&HistoryPoint::exhaustTemperature_K, blueInk, "EXHAUST");
        const auto head = series(&HistoryPoint::cylinderHeadTemperature_K, redInk, "CYL. HEAD");
        const auto oil = series(&HistoryPoint::oilTemperature_K, greenInk, "OIL");
        const auto coolant = series(&HistoryPoint::coolantTemperature_K, violetInk, "COOLANT");
        std::vector<const Series*> temperatures{&exhaust, &head};
        if (data.hasLubricationSystem) {
            temperatures.push_back(&oil);
        }
        if (data.hasCoolingSystem) {
            temperatures.push_back(&coolant);
        }
        drawChart(nextArea(), "TEMPERATURE K", now_s, 200, 1000, temperatures);
    }
    drawExhaustStrip(nextArea(), data);
    if (data.engineBlockPose) {
        const auto dx = series(&HistoryPoint::x_mm, blueInk, "X");
        const auto dy = series(&HistoryPoint::y_mm, redInk, "Y");
        const auto dz = series(&HistoryPoint::z_mm, greenInk, "Z");
        float limit = .1f;
        for (auto channel : {&dx, &dy, &dz}) {
            for (auto point : channel->values) limit = std::max(limit, std::abs(point.y));
        }
        limit = niceCeiling(limit);
        auto area = nextArea();
        drawEngineBlock({area.x, area.y, 192, area.height}, data.engineBlockPose);
        area.x += 194;
        area.width -= 194;
        drawChart(area, "DISPLACEMENT MM", now_s, -limit, limit, {&dx, &dy, &dz});
    }
}

bool GUI::dialogAvailable(std::size_t dialog) const {
    return dialog == audioDialog || dialog == atmosphereDialog || dialog == worldDialog || shownSettings.has_value();
}

void GUI::drawProfiles(const EngineDashboardData& data) {
    const float w = float(GetScreenWidth()), h = float(GetScreenHeight());
    const auto* archive = data.profiles;
    const auto* profile = archive ? archive->current() : nullptr;
    if (!profile) {
        drawText("NO PERFORMANCE PROFILES", w/2, h/2-24, 22, cream, Align::center);
        drawText("RETURN TO PLOTS AND SELECT RUN PROFILE", w/2, h/2+12, 13, dimCream, Align::center);
        return;
    }
    const auto button = [](Rectangle r, const char* text) { drawDialogButton(r, text, false, isPressedOver(r)); };
    button(olderTest, "< OLDER");
    button(newerTest, "NEWER >");
    button(deleteTest(w), "DELETE");
    drawText(profile->engine.substr(0, 40).c_str(), w/2, 24, 19, cream, Align::center);
    drawText(format("%d / %d    %s    %.1f C    MIX %.0f%%", int(archive->selected+1), int(archive->records.size()),
                    profile->stamp.c_str(), profile->temperature, profile->mixture*100), w/2, 56, 13, dimCream, Align::center);
    if (!archive->notice.empty()) drawText(archive->notice.c_str(), w-36, 25, 12, lampRed, Align::right);
    button(axisTest, pressureAxis ? "X: PRESSURE (KPA)" : "X: THROTTLE (%)");
    const auto choices = testSlices(*profile, pressureAxis);
    slice = std::clamp(slice, 0, int(choices.size())-1);
    const auto [fixed, boost] = choices[slice];
    button(testSlice(w,-1), "<");
    button(testSlice(w,1), ">");
    drawText(format(pressureAxis ? "%.0f%% THR   /   BLOWER %s   /   %d OF %d" : "%.2f KPA   /   BLOWER %s   /   %d OF %d",
                    pressureAxis ? 100*fixed : fixed, boost == 3 ? "FIXED" : boost == 2 ? "HIGH" : boost ? "LOW" : "OFF",
                    slice+1, int(choices.size())), w/2, 100, 15, cream, Align::center);
    constexpr std::array inks{blueInk, redInk, Color{28, 99, 69, 255}};
    std::vector<float> governors;
    for (const auto& v : profile->points)
        if (std::ranges::find(governors, v.governor) == governors.end() && governors.size() < inks.size())
            governors.push_back(v.governor);
    DrawRectangleRec({30,132,w-60,h-157}, paper);
    for (std::size_t i = 0; i < governors.size(); ++i)
        drawText(governors[i] ? format("GOV %.0f RPM", governors[i]) : "FIXED PITCH", 60+165*float(i), 145, 14, inks[i]);
    const performance::Point* detail = nullptr;
    float distance2 = 14*14;
    const auto mouse = GetMousePosition();
    const auto [low, high] = std::ranges::minmax_element(profile->points, {}, &performance::Point::pressure);
    const float minimum = std::floor(low->pressure/10)*10;
    const float maximum = std::max(minimum+10, std::ceil(high->pressure/10)*10);
    drawText("X STALLED    + UNSETTLED    /    HOVER FOR READINGS", w-56, 145, 13, redInk, Align::right);
    const auto chart = [&](int slot, const char* title, float performance::Point::*field) {
        const float width = (w-92)/2, height = (h-204)/2;
        const float x = 46 + (slot%2)*width, y = 172 + (slot/2)*height;
        const float left = x+62, top = y+30, dx = width-89, dy = height-62;
        float lo = 0, hi = .01f;
        for (const auto& v : profile->points) {
            hi = std::max(hi, v.*field);
            lo = std::min(lo, v.*field);
        }
        hi = niceCeiling(hi);
        if (lo < 0) lo = -niceCeiling(-lo);
        drawText(title, left, y+5, 15, blueInk);
        for (int i = 0; i <= 20; ++i) {
            const float xx = left+dx*i/20, yy = top+dy*i/20;
            const Color tint = i%5 ? Color{231, 205, 179, 255} : rule;
            DrawLineEx({left,yy},{left+dx,yy},1,tint);
            DrawLineEx({xx,top},{xx,top+dy},1,tint);
            if (!(i%5)) {
                drawText(format("%.3g", std::lerp(hi,lo,i/20.f)), left-8, yy-5, 11, blueInk, Align::right);
                drawText(pressureAxis ? format("%.1f", std::lerp(minimum,maximum,i/20.f)) : format("%d", i*5), xx, top+dy+7, 11, blueInk, Align::center);
            }
        }
        for (std::size_t i = 0; i < governors.size(); ++i) {
            std::optional<Vector2> prior;
            for (const auto& v : profile->points) {
                if ((pressureAxis ? v.throttle : v.pressure) != fixed || v.boost != boost || v.governor != governors[i]) continue;
                const float t = pressureAxis ? (v.pressure-minimum)/(maximum-minimum) : v.throttle;
                const Vector2 pt{left + t*dx, top + dy*((hi-v.*field)/(hi-lo))};
                const float d = (mouse.x-pt.x)*(mouse.x-pt.x) + (mouse.y-pt.y)*(mouse.y-pt.y);
                if (d < distance2) { detail = &v; distance2 = d; }
                if (prior && !v.quality) DrawLineEx(*prior, pt, 2, inks[i]);
                if (!v.quality) {
                    DrawCircleV(pt, 3.5f, inks[i]);
                    prior = pt;
                } else {
                    drawText(v.quality == 2 ? "X" : "+", pt.x, pt.y-8, 16, inks[i], Align::center);
                    prior.reset();
                }
            }
        }
    };
    chart(0, "SHAFT POWER / KW", &performance::Point::power);
    chart(1, "FUEL / KG PER HOUR", &performance::Point::fuel);
    chart(2, "CRANKSHAFT / RPM", &performance::Point::rpm);
    chart(3, "STATIC THRUST / N", &performance::Point::thrust);
    if (detail && !confirmDeletion) {
        const auto& v = *detail;
        const float x = mouse.x > w/2 ? mouse.x-334 : mouse.x+18;
        const float y = std::min(h-146,mouse.y-50);
        DrawRectangleRec({x,y,316,117},paper);
        DrawRectangleLinesEx({x,y,316,117},2,blueInk);
        drawText(format("%.1f KPA  /  %.0f%% THR  /  GOV %.0f", v.pressure, v.throttle*100, v.governor),x+12,y+10,13,blueInk);
        drawText(format("%.1f KW   %.2f KG/H   %.0f N", v.power, v.fuel, v.thrust),x+12,y+31,13,blueInk);
        drawText(format("RPM %.0f   PROP %.0f   %.1f DEG", v.rpm, v.propRPM, v.pitch),x+12,y+52,13,blueInk);
        drawText(format("MANIFOLD %.1f KPA", v.manifold),x+12,y+73,13,blueInk);
        drawText(format("%.1f S MEAN  /  %s", v.seconds, v.quality == 2 ? "STALLED" : v.quality ? "UNSETTLED" : "STEADY"),
                 x+12,y+94,13,redInk);
    }
    if (confirmDeletion) {
        DrawRectangleRec({0,0,w,h}, Fade(BLACK,.55f));
        drawPlate({w/2-285,h/2-70,570,140});
        drawText("Do you really want to delete performance profile?", w/2, h/2-38, 16, cream, Align::center);
        button(confirmTest(w,h,false), "CANCEL");
        button(confirmTest(w,h,true), "YES, DELETE");
    }
}

void GUI::drawConsolePage(const EngineDashboardData& data) {
    const float width = float(GetScreenWidth()), height = float(GetScreenHeight());
    ClearBackground(panelColor);
    drawPlate({10, 10, width - 20, height - 20});
    const auto layout = computeLayout(data.magnetosEnabled.size(), data.hasCoolingSystem);
    const auto back = layout.dialogButtons[electricButton];
    drawDialogButton(back, "RETURN", true, IsMouseButtonDown(MOUSE_BUTTON_LEFT) &&
                                          CheckCollisionPointRec(GetMousePosition(), back));
    if (consolePage == ConsolePage::profiles) {
        drawProfiles(data);
        return;
    }
    if (consolePage == ConsolePage::plots) {
        drawDialogButton(startTest, capturing ? "CANCEL" : "RUN PROFILE", false, isPressedOver(startTest));
        drawDialogButton(openProfiles, "PROFILES", false, isPressedOver(openProfiles));
        if (capturing) {
            drawText(format("%s  %d / %d", data.capture.phase, data.capture.done+1, data.capture.total),
                     width/2, 32, 18, cream, Align::center);
            DrawRectangleRec({width/2-140,60,280,8},brassDark);
            DrawRectangleRec({width/2-140,60,280.f*data.capture.done/data.capture.total,8},lampAmber);
        } else drawText("ENGINE RECORDER", width / 2, 42, 28, cream, Align::center);
        const float counterLeft = drawCounter(width - 42, 56, data.simulatedTime_s);
        drawLamp({counterLeft - 84, 56}, 7, data.paused ? lampAmber : lampRed, true);
        drawText(data.paused ? "HOLD" : "REC", counterLeft - 67, 49, 14, cream);
        drawPlots(32, 90, width - 64, height - 122, data);
        return;
    }
    drawText("ELECTRICAL SWITCHBOARD", width / 2, 74, 29, cream, Align::center);
    drawText("CIRCUIT BREAKERS / LOADS AND SUPPLY", width / 2, 113, 15, dimCream, Align::center);
    const float gridWatts = data.electrics ? data.electrics->gridPower_W : 0.f;
    const float range = gridWatts <= 1000 ? 1.f : gridWatts <= 5000 ? 5.f : gridWatts <= 20000 ? 20.f : 50.f;
    drawGauge({width - 126, 68}, 45, "GRID POWER", range == 1 ? "W" : "KW",
              {.minimum = 0, .maximum = range == 1 ? 1000.f : range,
               .majorStep = range == 1 ? 250.f : range / 5, .minorDivisions = 5},
              range == 1 ? gridWatts : gridWatts / 1000,
              range == 1 ? format("%.0f", gridWatts) : format("%.2f", gridWatts / 1000));
    const auto controls = breakerControls(data.electrics);
    const auto rows = breakerVisibleRows(height);
    const auto totalRows = (controls.size() + breakerColumns - 1) / breakerColumns;
    const auto first = std::min(breakerFirstRow, totalRows > rows ? totalRows - rows : 0);
    for (std::size_t cell = 0; cell < rows * breakerColumns; ++cell) {
        const auto index = first * breakerColumns + cell;
        if (index >= controls.size()) break;
        const auto& item = controls[index];
        const auto tile = breakerTile(cell, width);
        DrawRectangleRec(tile, {28, 29, 27, 255});
        DrawRectangleLinesEx(tile, 1, brassDark);
        drawEngraved(item.label, tile.x + 15, tile.y + 9, 12, cream);
        const bool toggle = item.kind == DialogKind::toggle;
        if (toggle) drawToggle({tile.x + 29, tile.y + 43}, item.value > 0, 0.8f);
        drawTextFitted10(item.text, tile.x + (toggle ? 55 : 15), tile.y + 38, tile.width - 70,
                         item.value < 0 ? dimCream : !toggle && item.value > 0 ? lampAmber : cream, Align::left);
    }
    if (totalRows > rows)
        drawText("SCROLL FOR MORE CIRCUITS", width / 2, height - supplyHeight - 27, 12, dimCream, Align::center);
#ifdef ENGINE_VULKAN_VIEW
    const auto& power = data.workshopPower;
    const std::array<std::string, supplyControls.size()> values{power.lamp ? "ON" : "OFF",
        format("%.1f %%", power.tap * 100), format("%.2f V", power.diode), format("%.0f %%", power.trim * 100)};
    for (std::size_t i = 0; i < supplyControls.size(); ++i) {
        const auto tile = supplyTile(i);
        DrawRectangleRec(tile, {28, 29, 27, 255});
        DrawRectangleLinesEx(tile, 1, brassDark);
        drawEngraved(supplyLabels[i], tile.x + 12, tile.y + 10, 12, cream);
        if (i == 0) {
            drawToggle({tile.x + 30, tile.y + 46}, power.lamp, .8f);
        } else {
            for (bool increase : {false, true}) {
                const auto arrow = supplyArrow(tile, increase);
                drawSideArrowButton(arrow, increase, isPressedOver(arrow));
            }
        }
        drawText(values[i].c_str(), tile.x + tile.width / 2, tile.y + 38, 16, lampAmber, Align::center);
    }
    if (data.electrics) {
        const auto& e = *data.electrics;
        drawText(format("GRID %.2f A    SECONDARY %.2f A    BRIDGE %.1f V    REG %.1f V    CART %.1f V    RADIO %.1f W",
                        e.mains_A, e.winding_A, e.bridge_V, e.target_V, e.cart_V, e.radio_W),
                 width / 2, height - 49, 14, cream, Align::center);
    }
#endif
}

#ifdef ENGINE_VULKAN_VIEW
void GUI::toggleWorkshopMenu(WorkshopMenu menu) {
    choosingWorkshop=false;
    clockDraft.reset();
    placeSearch.active = false;
    cancelInteraction();
    const std::size_t index = menu == WorkshopMenu::world ? worldDialog : std::size_t(menu);
    auto& state = dialogs[index];
    const bool opening = !state.open;
    for (std::size_t i = 0; i < editorDialog; ++i) {
        dialogs[i].open = false;
        std::erase(dialogOrder, Dialog(i));
    }
    if (menu != WorkshopMenu::world) {
        dialogs[worldDialog].open = false;
        std::erase(dialogOrder, Dialog(worldDialog));
    }
    state.open = opening;
    if (opening) dialogOrder.push_back(Dialog(index));
}

bool GUI::workshopMenuOpen(WorkshopMenu menu) const {
    return dialogs[menu == WorkshopMenu::world ? worldDialog : std::size_t(menu)].open;
}
namespace {
Rectangle searchPanel(float x, float y) {
    return {std::clamp(x,0.f,std::max(0.f,GetScreenWidth()-dialogWidth)),
            std::clamp(y,0.f,std::max(0.f,GetScreenHeight()-374.f)),dialogWidth,370};
}
}
bool GUI::readWorkshopMenus(EngineControlInput& input) {
    if (placeSearch.active) {
        const auto& d=dialogs[worldDialog];
        input.flyTo=placeSearch.controls(searchPanel(d.x,d.y));
        if (input.flyTo) toggleWorkshopMenu(WorkshopMenu::world);
        return true;
    }
    const bool captured=readDialogInput(input,false,true);
    if (input.openPlaceSearch) placeSearch.active=true;
    if (input.showWorkshops) choosingWorkshop=!choosingWorkshop;
    if (input.workshopLocationChange || input.returnToWorkshop) {
        input.viewSettings.reset(); // don't reapply the previous hangar's equipment
        toggleWorkshopMenu(WorkshopMenu::world);
    }
    return captured;
}
void GUI::drawWorkshopMenus(const EngineDashboardData& data) {
    if (!placeSearch.active) drawDialogs(data,false,true);
    else {
        const auto& d=dialogs[worldDialog];
        placeSearch.draw(searchPanel(d.x,d.y));
    }
}
#endif

bool GUI::readDialogInput(EngineControlInput& input, bool desk, bool workshop) {
    [[maybe_unused]] const auto inLayer = [&](std::size_t index) {
#ifdef ENGINE_VULKAN_VIEW
        return isWorkshopDialog(index) == workshop;
#else
        return !workshop;
#endif
    };
    for (std::size_t dialog = 0; dialog < dialogCount; ++dialog) {
        if (!dialogAvailable(dialog)) {
            std::erase(dialogOrder, Dialog(dialog));
        }
    }
    if (dialogOrder.empty()) {
        draggedDialog = activeDialog = activeControl = -1;
        return false;
    }
    const float width = float(GetScreenWidth());
    const float height = float(GetScreenHeight());
    for (std::size_t dialog = 0; dialog < dialogCount; ++dialog) {
        if (!inLayer(dialog)) continue;
        if (!desk && dialog == std::size_t(Dialog::editor)) continue;
        auto& state = dialogs[dialog];
        const float stateWidth = dialogWidth;
        if (state.open && !state.placed) {
            // Cascaded along the right side, below the header
            state.x = width - stateWidth - 30 - 30 * float(dialog);
            state.y = margin + headerHeight + margin + 20 + 30 * float(dialog % 6);
            state.placed = true;
        }
        if (dialog == std::size_t(Dialog::editor) && state.open && shownEditor.has_value()) {
            const auto graph = schematicViewport(schematicTop);
            state.x = graph.x + graph.width - dialogWidth;
            state.y = graph.y;
        }
        state.x = std::clamp(state.x, 0.0f, std::max(0.0f, width - stateWidth));
        state.y = std::clamp(state.y, 0.0f, std::max(0.0f, height - dialogTitleHeight));
    }

    const Vector2 mouse = GetMousePosition();
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        draggedDialog = activeDialog = activeControl = -1;
    }
    Settings settings = shownSettings.value_or(Settings{});
    const auto apply = [&](const DialogControl& control, float value) {
        if (control.kind == DialogKind::toggle) input.switchClicked = true;
        if (!control.set) return;
        control.set(settings, input, value);
        if (shownSettings) {
            input.viewSettings = settings;
            shownSettings = settings;
        }
    };
    if (draggedDialog >= 0 && inLayer(std::size_t(draggedDialog))) {
        auto& state = dialogs[std::size_t(draggedDialog)];
        state.x = std::clamp(mouse.x - dragOffsetX, 0.0f,
                             std::max(0.0f, width - dialogWidth));
        state.y = std::clamp(mouse.y - dragOffsetY, 0.0f, std::max(0.0f, height - dialogTitleHeight));
        return true;
    }
    if (activeControl >= 0 && inLayer(std::size_t(activeDialog))) {
        const auto& state = dialogs[std::size_t(activeDialog)];
        const auto controls =
            dialogControls(std::size_t(activeDialog), settings, shownRanges, shownAvatarName, shownAudio, shownAir,
                           shownWorld,
                           shownEditor,choosingWorkshop,clockDraft);
        if (state.open && std::size_t(activeControl) < controls.size()) {
            const auto& control = controls[std::size_t(activeControl)];
            const Rectangle row =
                dialogRow(dialogArea(std::size_t(activeDialog), state.x, state.y, controls.size()),
                          std::size_t(activeControl));
            apply(control, sliderValue(row, control, mouse.x));
            return true;
        }
        activeDialog = activeControl = -1;
    }

    // The topmost open dialog under the mouse takes it.
    for (auto it = dialogOrder.rbegin(); it != dialogOrder.rend(); ++it) {
        const std::size_t dialog = std::size_t(*it);
        if (!inLayer(dialog)) continue;
        if (!desk && dialog == std::size_t(Dialog::editor)) continue;
        const auto& state = dialogs[dialog];
        const auto controls =
            dialogControls(dialog, settings, shownRanges, shownAvatarName, shownAudio, shownAir, shownWorld, shownEditor,choosingWorkshop,clockDraft);
        const Rectangle area = dialogArea(dialog, state.x, state.y, controls.size());
        if (!state.open || !CheckCollisionPointRec(mouse, area)) {
            continue;
        }
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            std::erase(dialogOrder, Dialog(dialog));
            if (dialog != editorDialog && CheckCollisionPointRec(mouse, dialogCloseBox(area))) {
                dialogs[dialog].open = false;
                return true;
            }
            dialogOrder.push_back(Dialog(dialog));
            if (mouse.y < area.y + dialogTitleHeight && dialog != std::size_t(Dialog::editor)) {
                draggedDialog = int(dialog);
                dragOffsetX = mouse.x - area.x;
                dragOffsetY = mouse.y - area.y;
                return true;
            }
            for (std::size_t index = 0; index < controls.size(); ++index) {
                const auto& control = controls[index];
                const Rectangle row = dialogRow(area, index);
                const Rectangle hit = dialogHitArea(row, control);
                if (!CheckCollisionPointRec(mouse, hit)) {
                    continue;
                }
                if (control.kind == DialogKind::slider) {
                    activeDialog = int(dialog);
                    activeControl = int(index);
                    apply(control, sliderValue(row, control, mouse.x));
                } else {
                    apply(control, mouse.x < hit.x + hit.width / 2 ? -1.0f : 1.0f);
                }
                break;
            }
            return true;
        }
        // The mouse wheel turns a slider by 2 % of its range a notch, or steps a cycle.
        const float wheel = GetMouseWheelMove();
        if (wheel != 0) {
            for (std::size_t index = 0; index < controls.size(); ++index) {
                const auto& control = controls[index];
                if (!CheckCollisionPointRec(mouse, dialogRow(area, index))) {
                    continue;
                }
                if (control.kind == DialogKind::slider) {
                    const float step = control.wheelStep ? control.wheelStep : .02f * (control.maximum - control.minimum);
                    apply(control, std::clamp(control.value + wheel * step, control.minimum, control.maximum));
                } else if (control.kind == DialogKind::cycle) {
                    apply(control, wheel < 0 ? -1.0f : 1.0f);
                }
            }
        }
        return true;
    }
    return false;
}

void GUI::drawDialogs(const EngineDashboardData& data, bool desk, bool workshop) {
    const Vector2 mouse = GetMousePosition();
    const bool mouseDown = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    for (const Dialog dialog : dialogOrder) {
        const std::size_t index = std::size_t(dialog);
#ifdef ENGINE_VULKAN_VIEW
        if (isWorkshopDialog(index) != workshop) continue;
#else
        if (workshop) continue;
#endif
        if (!desk && dialog == Dialog::editor) continue;
        const auto& state = dialogs[index];
        if (!state.open || !state.placed) {
            continue;
        }
        if (!dialogAvailable(index)) {
            continue;
        }
        const bool topmost = workshop || dialog == dialogOrder.back() || isWorkshopDialog(std::size_t(dialogOrder.back()));
        const auto controls = dialogControls(index, data.viewSettings.value_or(Settings{}), data.viewRanges,
                                             data.avatarName, data.audio, data.air, data.world, data.editor,choosingWorkshop,clockDraft);
        const Rectangle area = dialogArea(index, state.x, state.y, controls.size());
        DrawRectangleRec({area.x + 6, area.y + 8, area.width, area.height}, Fade(BLACK, 0.35f));
        drawPlate(area);
        // Title strip and the close button
        const Rectangle title{area.x + 16, area.y + 4, area.width - 32, dialogTitleHeight - 6};
        DrawRectangleRec(title, {18, 18, 16, 255});
        DrawRectangleLinesEx(title, 1, brassDark);
        const char* heading=index!=worldDialog ? dialogTitles[index] :
                            clockDraft ? "WORLD / LOCAL TIME" : data.world.freeCamera ? "WORLD" : dialogTitles[index];
        drawEngraved(heading,
                     title.x + 8, title.y + title.height / 2 - 5, 10,
                     topmost ? cream : dimCream);
        if (dialog != Dialog::editor) {
            const Rectangle close = dialogCloseBox(area);
            const bool closePressed = topmost && mouseDown && CheckCollisionPointRec(mouse, close);
            DrawRectangleRec(close, closePressed ? brassDark : brass);
            DrawRectangleLinesEx(close, 1, brassDark);
            const Vector2 middle{close.x + close.width / 2, close.y + close.height / 2 + (closePressed ? 1.0f : 0.0f)};
            DrawLineEx({middle.x - 4, middle.y - 4}, {middle.x + 4, middle.y + 4}, 2, engraving);
            DrawLineEx({middle.x - 4, middle.y + 4}, {middle.x + 4, middle.y - 4}, 2, engraving);
        }
        for (std::size_t control = 0; control < controls.size(); ++control) {
            const auto& item = controls[control];
            const Rectangle row = dialogRow(area, control);
            const float rowMiddle = row.y + row.height / 2;
            if (item.label[0] != 0) {
                drawEngraved(item.label, row.x + 16, rowMiddle - 5, 10, cream);
            }
            const Rectangle hit = dialogHitArea(row, item);
            const bool pressed = topmost && mouseDown && CheckCollisionPointRec(mouse, hit);
            switch (item.kind) {
            case DialogKind::slider: {
                const Rectangle slot = dialogSliderSlot(row);
                DrawRectangleRec(slot, {6, 6, 5, 255});
                DrawRectangleLinesEx({slot.x - 1, slot.y - 1, slot.width + 2, slot.height + 2}, 1, brassDark);
                const float span = item.maximum - item.minimum;
                // End marks, and a middle mark on the ranges about zero
                for (const float mark : {0.0f, 0.5f, 1.0f}) {
                    if (mark == 0.5f && !(item.minimum < 0 && item.maximum > 0)) {
                        continue;
                    }
                    const float x = slot.x + slot.width * mark;
                    DrawLineEx({x, slot.y - 6}, {x, slot.y - 3}, 1, dimCream);
                    DrawLineEx({x, slot.y + slot.height + 3}, {x, slot.y + slot.height + 6}, 1, dimCream);
                }
                const float fraction = span > 0 ? std::clamp((item.value - item.minimum) / span, 0.0f, 1.0f) : 0;
                const float knobX = slot.x + slot.width * fraction;
                const bool held = activeDialog == int(index) && activeControl == int(control);
                const Rectangle knob{knobX - 5, rowMiddle - 9, 10, 18};
                DrawRectangleRec({knob.x + 1, knob.y + 2, knob.width, knob.height}, Fade(BLACK, 0.5f));
                DrawRectangleRec(knob, held ? brassDark : brass);
                DrawRectangleRec({knob.x, knob.y, knob.width, 2}, brassLight);
                DrawLineEx({knobX, knob.y + 4}, {knobX, knob.y + knob.height - 4}, 1, engraving);
                drawTextFitted10(item.text, row.x + row.width - 14, rowMiddle - 5, dialogValueWidth - 4, cream,
                                 Align::right);
                break;
            }
            case DialogKind::toggle: {
                const bool on = item.value != 0;
                const Vector2 base{hit.x + 14, rowMiddle};
                drawToggle(base, on, 0.55f);
                drawText(item.text.c_str(), base.x + 16, rowMiddle - 5, 10, on ? cream : dimCream);
                break;
            }
            case DialogKind::button:
                drawDialogButton(hit, item.text.c_str(), false, pressed);
                break;
            case DialogKind::readout: {
                const Color color = item.value > 0 ? lampAmber : item.value < 0 ? dimCream : cream;
                if (item.label[0] != 0) {
                    drawTextFitted10(item.text, row.x + row.width - 16, rowMiddle - 5,
                                     row.width - dialogSliderLeft - 16, color, Align::right);
                } else {
                    drawTextFitted10(item.text, row.x + row.width / 2, rowMiddle - 5, row.width - 32, color,
                                     Align::center);
                }
                break;
            }
            case DialogKind::cycle: {
                const Rectangle previous{hit.x, rowMiddle - 8, 18, 16};
                const Rectangle next{hit.x + hit.width - 18, rowMiddle - 8, 18, 16};
                drawSideArrowButton(previous, false, pressed && mouse.x < hit.x + hit.width / 2);
                drawSideArrowButton(next, true, pressed && mouse.x >= hit.x + hit.width / 2);
                drawTextFitted10(item.text, hit.x + hit.width / 2, rowMiddle - 5, hit.width - 48, cream,
                                 Align::center);
                break;
            }
            }
        }
    }
}
