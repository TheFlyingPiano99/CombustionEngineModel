#include "gui.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <raylib.h>
#include <raymath.h>
#ifdef ENGINE_VULKAN_VIEW
#include "workshop_ui_bindings.hpp"
#endif

namespace {
    constexpr double historyWindow_s = 30.0;
    constexpr float margin = 12;
    constexpr float headerHeight = 72;             // two rows: name plate and status, then the selector plates
    constexpr float footerHeight = 40;
    constexpr std::size_t editorDialog = 5;
    constexpr std::size_t electricDialog = 4;
    constexpr bool isWorkshopDialog(std::size_t index) { return index < electricDialog; }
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
    constexpr Color propNeedle{235, 130, 50, 255};
    constexpr Color lampGreen{90, 230, 100, 255};
    constexpr Color lampAmber{255, 170, 40, 255};
    constexpr Color lampRed{240, 60, 40, 255};
    // CRT screens
    constexpr Color crtBackground{6, 20, 12, 255};
    constexpr Color crtGrid{30, 84, 48, 255};
    constexpr Color phosphor{120, 255, 150, 255};
    constexpr Color dimPhosphor{70, 170, 100, 255};
    constexpr Color amberPhosphor{255, 180, 70, 255};
    constexpr Color coolantPhosphor{110, 190, 255, 255};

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

    void drawTachometer(Vector2 center, float radius, const EngineGaugeRanges& ranges, float crankRpm, float propRpm,
                        float crankNeedle, float propNeedleValue) {
        const Dial dial{.minimum = 0, .maximum = ranges.tachometerMaximum_rpm, .majorStep = ranges.tachometerStep_rpm,
                        .minorDivisions = 5, .labelDivisor = 100, .greenFrom = ranges.tachometerGreenFrom_rpm,
                        .greenTo = ranges.tachometerGreenTo_rpm, .redFrom = ranges.tachometerRedFrom_rpm};
        drawBezel(center, radius);
        drawDial(center, radius, dial, 20);
        drawText("R.P.M. x100", center.x, center.y - radius * 0.36f, 10, dialInk, Align::center);
        drawText("ENGINE", center.x - 6, center.y + radius * 0.2f, 10, dialInk, Align::right);
        drawText("PROP", center.x + 6, center.y + radius * 0.2f, 10, propNeedle, Align::left);
        drawReadoutWindow({center.x, center.y + radius * 0.48f}, format("%4.0f", wholeForDisplay(crankRpm)), 20, cream);
        drawText(format("PROP %4.0f", wholeForDisplay(propRpm)), center.x, center.y + radius * 0.64f, 10, propNeedle,
                 Align::center);
        drawNeedle(center, radius * 0.66f, dialAngle(propNeedleValue, dial.minimum, dial.maximum), 3, propNeedle);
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

    // ---- CRT screens ----

    // Draws the bezel and the dark screen; returns the screen area.
    Rectangle drawCrtBezel(Rectangle area) {
        DrawRectangleRounded({area.x + 3, area.y + 4, area.width, area.height}, 0.12f, 8, Fade(BLACK, 0.4f));
        DrawRectangleRounded(area, 0.12f, 8, {24, 24, 22, 255});
        DrawRectangleRounded({area.x + 2, area.y + 2, area.width - 4, area.height - 4}, 0.12f, 8, {44, 44, 40, 255});
        const Rectangle screen{area.x + 8, area.y + 8, area.width - 16, area.height - 16};
        DrawRectangleRounded({screen.x - 2, screen.y - 2, screen.width + 4, screen.height + 4}, 0.08f, 8, engraving);
        DrawRectangleRounded(screen, 0.08f, 8, crtBackground);
        DrawEllipse(int(screen.x + screen.width / 2), int(screen.y + screen.height / 2), screen.width * 0.45f,
                    screen.height * 0.45f, Fade(phosphor, 0.025f));
        return screen;
    }

    // Scanlines, darkened edges and a reflection on the glass.
    void drawCrtGlass(Rectangle screen) {
        for (float y = screen.y + 1; y < screen.y + screen.height; y += 3) {
            DrawRectangleRec({screen.x, y, screen.width, 1}, Fade(BLACK, 0.28f));
        }
        const int x = int(screen.x);
        const int top = int(screen.y);
        const int width = int(screen.width);
        const int height = int(screen.height);
        constexpr int edge = 12;
        DrawRectangleGradientH(x, top, edge, height, Fade(BLACK, 0.5f), Fade(BLACK, 0));
        DrawRectangleGradientH(x + width - edge, top, edge, height, Fade(BLACK, 0), Fade(BLACK, 0.5f));
        DrawRectangleGradientV(x, top, width, edge, Fade(BLACK, 0.4f), Fade(BLACK, 0));
        DrawRectangleGradientV(x, top + height - edge, width, edge, Fade(BLACK, 0), Fade(BLACK, 0.4f));
        DrawRectangleGradientV(x, top, width, int(screen.height * 0.4f), Fade(WHITE, 0.05f), Fade(WHITE, 0));
    }

    void drawDashedLine(Vector2 from, Vector2 to, Color color) {
        const float length = std::hypot(to.x - from.x, to.y - from.y);
        if (length <= 0) {
            return;
        }
        const Vector2 direction{(to.x - from.x) / length, (to.y - from.y) / length};
        for (float s = 0; s < length; s += 7) {
            const float e = std::min(length, s + 3);
            DrawLineEx({from.x + direction.x * s, from.y + direction.y * s},
                       {from.x + direction.x * e, from.y + direction.y * e}, 1, color);
        }
    }

    // Phosphor trace with a soft glow, blended additively like light on the screen.
    void drawTrace(const std::vector<Vector2>& points, Color color) {
        if (points.size() < 2) {
            return;
        }
        BeginBlendMode(BLEND_ADDITIVE);
        DrawSplineLinear(points.data(), int(points.size()), 6, Fade(color, 0.10f));
        DrawSplineLinear(points.data(), int(points.size()), 3, Fade(color, 0.22f));
        DrawSplineLinear(points.data(), int(points.size()), 1.5f, color);
        EndBlendMode();
    }

    struct Series {
        std::vector<Vector2> values;   // (time since the start of the chart window, value)
        Color color;
        const char* label;
    };

    // CRT strip chart of the last historyWindow_s; the vertical range grows to fit the data.
    void drawChart(Rectangle area, const char* title, double now_s, float minimum, float defaultMaximum,
                   const std::vector<const Series*>& series) {
        const Rectangle screen = drawCrtBezel(area);
        const Rectangle plot{screen.x + 42, screen.y + 24, screen.width - 52, screen.height - 32};
        float peak = defaultMaximum;
        for (const auto* s : series) {
            for (const auto& point : s->values) {
                if (std::isfinite(point.y)) {
                    peak = std::max(peak, point.y * 1.05f);
                }
            }
        }
        const float maximum = peak > defaultMaximum ? minimum + niceCeiling(peak - minimum) : defaultMaximum;

        drawText(title, screen.x + 8, screen.y + 5, 10, phosphor);
        float labelX = screen.x + 18 + textWidth(title, 10);
        // The legend tightens its spacing in narrow windows and leaves out entries that still do not fit.
        float legendWidth = 0;
        for (const auto* s : series) {
            legendWidth += 14 + textWidth(s->label, 10);
        }
        const float legendRight = screen.x + screen.width - 8;
        const float spacing = series.size() < 2
                                  ? 0
                                  : std::clamp((legendRight - labelX - legendWidth) / float(series.size() - 1), 8.0f,
                                               14.0f);
        for (const auto* s : series) {
            if (labelX + 14 + textWidth(s->label, 10) > legendRight) {
                break;
            }
            DrawRectangleRec({labelX, screen.y + 9, 10, 2}, s->color);
            drawText(s->label, labelX + 14, screen.y + 5, 10, s->color);
            labelX += 14 + textWidth(s->label, 10) + spacing;
        }
        for (int line = 0; line <= 4; ++line) {
            const float y = plot.y + plot.height * float(line) / 4;
            const float value = maximum - (maximum - minimum) * float(line) / 4;
            drawDashedLine({plot.x, y}, {plot.x + plot.width, y}, crtGrid);
            drawText(maximum - minimum >= 20 ? format("%.4g", std::round(value)) : format("%.3g", value), plot.x - 6,
                     y - 5, 10, dimPhosphor, Align::right);
        }
        const double start_s = now_s - historyWindow_s;
        for (double t = std::ceil(start_s / 5) * 5; t <= now_s; t += 5) {
            const float x = plot.x + plot.width * float((t - start_s) / historyWindow_s);
            drawDashedLine({x, plot.y}, {x, plot.y + plot.height}, crtGrid);
        }
        std::vector<Vector2> points;
        for (const auto* s : series) {
            points.clear();
            for (const auto& value : s->values) {
                if (!std::isfinite(value.y)) {
                    continue;
                }
                const float fx = value.x / float(historyWindow_s);
                const float fy = std::clamp((value.y - minimum) / (maximum - minimum), 0.0f, 1.0f);
                points.push_back({plot.x + plot.width * fx, plot.y + plot.height * (1 - fy)});
            }
            drawTrace(points, s->color);
        }
        drawCrtGlass(screen);
    }

    void drawEngineBlock(Rectangle area, const std::optional<EngineBlockPose<float>>& pose) {
        const Rectangle screen = drawCrtBezel(area);
        drawText("ENGINE BLOCK - MOTION EXAGGERATED", screen.x + 8, screen.y + 5, 10, phosphor);
        if (pose) {
            const auto& [x, y, z] = pose->position_m;
            const auto& [roll, pitch, yaw] = pose->orientation_rad;
            const Vector2 center{screen.x + screen.width * 0.26f, screen.y + (screen.height + 16) / 2};
            const float size = (screen.height - 18) * 0.30f;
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
            BeginScissorMode(int(screen.x), int(screen.y + 17), int(screen.width * 0.52f), int(screen.height - 19));
            wireframe(false, dimPhosphor);
            wireframe(true, amberPhosphor);
            EndScissorMode();
            const float readoutX = screen.x + screen.width * 0.53f;
            drawText(format("XYZ MM: %+.2f %+.2f %+.2f", 1000 * x, 1000 * y, 1000 * z),
                     readoutX, center.y - 12, 10, phosphor);
            drawText(format("RPY DEG: %+.2f %+.2f %+.2f", RAD2DEG * roll, RAD2DEG * pitch, RAD2DEG * yaw),
                     readoutX, center.y + 2, 10, phosphor);
        }
        drawCrtGlass(screen);
    }

    // Min/max envelope per pixel column, so every pressure pulse stays visible at any zoom.
    void drawOscilloscope(Rectangle area, const std::vector<float>& wave, double samplePeriod_s) {
        const Rectangle screen = drawCrtBezel(area);
        const double window_ms = double(wave.size()) * samplePeriod_s * 1000;
        drawText(format("EXHAUST PRESSURE - LAST %.0f MS - WHAT YOU HEAR", window_ms), screen.x + 8, screen.y + 5, 10,
                 phosphor);
        const Rectangle plot{screen.x + 42, screen.y + 24, screen.width - 52, screen.height - 32};
        for (int line = 0; line <= 4; ++line) {
            const float y = plot.y + plot.height * float(line) / 4;
            drawDashedLine({plot.x, y}, {plot.x + plot.width, y}, crtGrid);
        }
        for (int line = 0; line <= 10; ++line) {
            const float x = plot.x + plot.width * float(line) / 10;
            drawDashedLine({x, plot.y}, {x, plot.y + plot.height}, crtGrid);
        }
        if (wave.size() >= 2) {
            const auto [low, high] = std::minmax_element(wave.begin(), wave.end());
            const float span = std::max(*high - *low, 0.5f);
            const float bottom = *low - span * 0.05f;
            const float range = span * 1.1f;
            drawText(format("%.1f", bottom + range), plot.x - 6, plot.y - 5, 10, dimPhosphor, Align::right);
            drawText("KPA", plot.x - 6, plot.y + plot.height / 2 - 5, 10, dimPhosphor, Align::right);
            drawText(format("%.1f", bottom), plot.x - 6, plot.y + plot.height - 5, 10, dimPhosphor, Align::right);
            const int columns = std::max(1, int(plot.width));
            BeginBlendMode(BLEND_ADDITIVE);
            for (int column = 0; column < columns; ++column) {
                const std::size_t first = wave.size() * std::size_t(column) / std::size_t(columns);
                const std::size_t last =
                    std::max(first + 1, wave.size() * std::size_t(column + 1) / std::size_t(columns));
                const auto [minimum, maximum] =
                    std::minmax_element(wave.begin() + first, wave.begin() + std::min(last, wave.size()));
                const float yLow = plot.y + plot.height * (1 - (*minimum - bottom) / range);
                const float yHigh = plot.y + plot.height * (1 - (*maximum - bottom) / range);
                const float x = plot.x + float(column);
                DrawLineEx({x, yLow + 2}, {x, yHigh - 3}, 3, Fade(phosphor, 0.12f));
                DrawLineEx({x, yLow}, {x, yHigh - 1}, 1, phosphor);
            }
            EndBlendMode();
        }
        drawCrtGlass(screen);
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
        Rectangle volumePlate;
        Rectangle volumeTrack;
        Vector2 muteLamp;
        std::vector<Vector2> magnetoSwitches;
        float magnetoSwitchWidth;
        Vector2 starterButton;
        Vector2 clutchLamp;
        Vector2 pauseLamp;
        Rectangle gearWindow;                  // propeller gear ratio readout in the tachometer plate corner
        Rectangle gearUpButton;
        Rectangle gearDownButton;
        Rectangle fuelGauge;                   // fuel reserve sight glass in the opposite corner
        Vector2 lowFuelLamp;
        Vector2 overspeedLamp;                 // below the LOW FUEL lamp
        Vector2 tipVortexLamp;                 // propeller sound switches in the top right corner
        Vector2 propwashLamp;
        Rectangle nameplate;                   // engine name plate with the engine selector arrows
        Rectangle previousEngineButton;
        Rectangle nextEngineButton;
        std::array<Rectangle, 7> dialogButtons;   // second header row: camera, smoke, avatar, obstacle, electrics,
                                                  // editor, plots
        Rectangle audioBufferPlate;            // audio buffer size selector after the dialog buttons
        Rectangle audioBufferUpButton;
        Rectangle audioBufferDownButton;
        Rectangle audioRatePlate;              // audio sample rate selector
        Rectangle audioRateUpButton;
        Rectangle audioRateDownButton;
        Rectangle pitchPlate;                  // propeller pitch: blade angle scale and the coarse / fine arrows
        Rectangle pitchScale;
        Rectangle pitchCoarseButton;
        Rectangle pitchFineButton;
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
            layout.leverSlots[lever] = {cx - 6, quadrant.y + 58, 12, std::max(20.0f, quadrant.height - 58 - 88)};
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
        layout.clutchLamp = {switches.x + 206, bottomRow};
        layout.pauseLamp = {switches.x + 300, bottomRow};

        // Bottom right corner of the tachometer plate, clear of the round dial
        const Rectangle& tach = layout.tachPlate;
        layout.gearWindow = {tach.x + tach.width - 92, tach.y + tach.height - 34, 54, 20};
        const float buttonX = layout.gearWindow.x + layout.gearWindow.width + 4;
        layout.gearUpButton = {buttonX, layout.gearWindow.y - 2, 22, 11};
        layout.gearDownButton = {buttonX, layout.gearWindow.y + 11, 22, 11};
        layout.fuelGauge = {tach.x + 14, layout.gearWindow.y, 78, 20};
        layout.lowFuelLamp = {tach.x + 22, tach.y + 22};
        layout.overspeedLamp = {tach.x + 22, tach.y + 46};
        layout.tipVortexLamp = {tach.x + tach.width - 22, tach.y + 22};
        layout.propwashLamp = {tach.x + tach.width - 22, tach.y + 46};

        const Rectangle& header = layout.header;
        constexpr float rowHeight = 28;
        layout.nameplate = {header.x + 20, header.y + 6, 340, rowHeight};
        const float plateMiddle = layout.nameplate.y + layout.nameplate.height / 2;
        layout.previousEngineButton = {layout.nameplate.x + 16, plateMiddle - 8, 18, 16};
        layout.nextEngineButton = {layout.nameplate.x + layout.nameplate.width - 34, plateMiddle - 8, 18, 16};
        const float rowY = layout.nameplate.y + rowHeight + 4;
        const float rowMiddle = rowY + rowHeight / 2;
        constexpr float dialogButtonWidth = 70;
        for (std::size_t button = 0, slot = 0; button < layout.dialogButtons.size(); ++button) {
            if (button == editorDialog) continue;
#ifdef ENGINE_VULKAN_VIEW
            if (isWorkshopDialog(button)) continue;
#endif
            layout.dialogButtons[button] = {layout.nameplate.x + float(slot++) * (dialogButtonWidth + 6), rowY + 2,
                                            dialogButtonWidth, rowHeight - 4};
        }
        const Rectangle& lastButton = layout.dialogButtons.back();
        layout.audioBufferPlate = {lastButton.x + lastButton.width + 12, rowY, 160, rowHeight};
        const float bufferButtonX = layout.audioBufferPlate.x + layout.audioBufferPlate.width - 28;
        layout.audioBufferUpButton = {bufferButtonX, rowMiddle - 12, 22, 11};
        layout.audioBufferDownButton = {bufferButtonX, rowMiddle + 1, 22, 11};
        layout.audioRatePlate = {layout.audioBufferPlate.x + layout.audioBufferPlate.width + 12, rowY, 160, rowHeight};
        const float rateButtonX = layout.audioRatePlate.x + layout.audioRatePlate.width - 28;
        layout.audioRateUpButton = {rateButtonX, rowMiddle - 12, 22, 11};
        layout.audioRateDownButton = {rateButtonX, rowMiddle + 1, 22, 11};
        const float volumeX = layout.audioRatePlate.x + layout.audioRatePlate.width + 12;
        const float volumeWidth = std::min(210.0f, header.x + header.width - 12 - volumeX);
        const float volumeRight = volumeX + volumeWidth;
        layout.volumePlate = {volumeX, rowY, volumeWidth, rowHeight};
        layout.volumeTrack = {volumeX + 40, rowMiddle - 2, volumeWidth - 102, 4};
        layout.muteLamp = {volumeRight - 15, rowMiddle};

        layout.pitchPlate = {quadrant.x + (quadrant.width - 240) / 2, quadrant.y + quadrant.height - 36, 240, rowHeight};
        const float pitchMiddle = layout.pitchPlate.y + rowHeight / 2;
        layout.pitchScale = {layout.pitchPlate.x + 64, pitchMiddle - 2, 60, 4};
        const float pitchButtonX = layout.pitchPlate.x + layout.pitchPlate.width - 28;
        layout.pitchCoarseButton = {pitchButtonX, pitchMiddle - 12, 22, 11};
        layout.pitchFineButton = {pitchButtonX, pitchMiddle + 1, 22, 11};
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

    // The sound switch and its label share a click target.
    Rectangle soundLampHitArea(Vector2 lamp) {
        return {lamp.x - 92, lamp.y - 11, 106, 22};
    }

    void drawPropellerSoundSwitches(const Layout& layout, bool tipVortex, bool propwash) {
        drawToggle(layout.tipVortexLamp, tipVortex, 0.5f);
        drawEngraved("TIP VORTEX", layout.tipVortexLamp.x - 14, layout.tipVortexLamp.y - 5, 10, cream, Align::right);
        drawToggle(layout.propwashLamp, propwash, 0.5f);
        drawEngraved("PROPWASH", layout.propwashLamp.x - 14, layout.propwashLamp.y - 5, 10, cream, Align::right);
    }

    // A toggle and its engraved label to the right, clicked as one switch.
    Rectangle labelledLampHitArea(Vector2 lamp) {
        return {lamp.x - 11, lamp.y - 11, 128, 22};
    }

    Rectangle leverHitArea(const Rectangle& slot) {
        return {slot.x - 30, slot.y - 14, slot.width + 60, slot.height + 28};
    }

    Rectangle gearSelectorArea(const Layout& layout) {
        const Rectangle& window = layout.gearWindow;
        return {window.x - 4, window.y - 18, window.width + 34, window.height + 22};
    }

    // Brass push button with an engraved arrow; sinks while pressed.
    void drawArrowButton(Rectangle area, bool up, bool pressed) {
        DrawRectangleRec({area.x + 1, area.y + 2, area.width, area.height}, Fade(BLACK, 0.45f));
        DrawRectangleRec(area, pressed ? brassDark : brass);
        DrawRectangleRec({area.x, area.y, area.width, 1}, pressed ? brassDark : brassLight);
        const float cx = area.x + area.width / 2;
        const float cy = area.y + area.height / 2 + (pressed ? 1.0f : 0.0f);
        const Vector2 tip{cx, up ? cy - 3 : cy + 3};
        const Vector2 left{cx - 4, up ? cy + 3 : cy - 3};
        const Vector2 right{cx + 4, up ? cy + 3 : cy - 3};
        // raylib fills counter-clockwise triangles only
        if (up) {
            DrawTriangle(tip, left, right, engraving);
        } else {
            DrawTriangle(tip, right, left, engraving);
        }
    }

    void drawGearSelector(const Layout& layout, float gearRatio) {
        const Rectangle& window = layout.gearWindow;
        drawEngraved("GEAR RATIO", window.x - 2, window.y - 14, 10, cream);
        DrawRectangleRec({window.x - 1, window.y - 1, window.width + 2, window.height + 2}, brassDark);
        DrawRectangleRec(window, {6, 6, 5, 255});
        drawText(format("%.2f:1", gearRatio), window.x + window.width / 2, window.y + 4, 12, propNeedle, Align::center);
        const Vector2 mouse = GetMousePosition();
        const bool mouseDown = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
        drawArrowButton(layout.gearUpButton, true, mouseDown && CheckCollisionPointRec(mouse, layout.gearUpButton));
        drawArrowButton(layout.gearDownButton, false,
                        mouseDown && CheckCollisionPointRec(mouse, layout.gearDownButton));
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
    draggingVolume = false;
    schematicDragged.reset();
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

    constexpr std::array<const char*, 7> dialogTitles{"CAMERA", "SMOKE RAKE", "ENGINEER", "FLOW OBSTACLE",
                                                      "ELECTRICAL SYSTEM", "ENGINE EDITOR", "ENGINE PLOTS"};
    constexpr std::array<const char*, 7> dialogCaptions{"CAMERA", "SMOKE", "AVATAR", "OBSTACLE", "ELECTRIC", "",
                                                        "PLOTS"};

    // The plots window has no controls: its body is a stack of small CRT screens.
    constexpr std::size_t plotsDialog = 6;
    constexpr float plotsDialogWidth = 560;
    constexpr float plotScreenHeight = 86;
    constexpr float plotScreenGap = 6;
    constexpr int plotScreenCount = 6;

    float dialogWidthOf(std::size_t dialog) {
        return dialog == plotsDialog ? plotsDialogWidth : dialogWidth;
    }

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
    std::size_t breakerVisibleRows(float height) {
        return std::size_t(std::max(1.0f, std::floor((height - breakerTop - 30) / breakerRowHeight)));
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
                                              const std::optional<ElectricsReading>& electrics,
                                              const std::optional<EditorReading>& editor) {
        if (dialog == 4) {
            return electricsControls(electrics);
        }
        if (dialog == 5) {
            return editorControls(editor);
        }
        if (dialog == plotsDialog) {
            return {};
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
            if (settings.xray || settings.editor) {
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
            const char* direction = smoke.horizontal ? (smoke.position < 0 ? "DOWN" : "UP")
                                                     : (smoke.position < 0 ? "LEFT" : "RIGHT");
            slider({DialogKind::slider, smoke.horizontal ? "HEIGHT" : "POSITION",
                    percent < 0.5f ? "MIDDLE" : format("%s %.0f %%", direction, percent), smoke.position, -1, 1, {}},
                   [](Settings& s, float value) { s.smoke.position = value; });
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

    Rectangle dialogArea(std::size_t dialog, float x, float y, std::size_t controlCount) {
        if (dialog == plotsDialog) {
            return {x, y, plotsDialogWidth,
                    dialogTitleHeight + 6 + plotScreenCount * plotScreenHeight + (plotScreenCount - 1) * plotScreenGap
                        + 10};
        }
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
            edit.label = first == std::string::npos ? std::string{} : draft.substr(first, draft.find_last_not_of(' ') - first + 1);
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
    constexpr float gearRatioStep = 0.05f;             // per key press, button click or wheel notch
    if (IsKeyPressed(KEY_G) || IsKeyPressedRepeat(KEY_G)) {
        input.gearRatioChange += fine ? -gearRatioStep : gearRatioStep;
    }
    const float pitchRate_deg_s = fine ? 2.0f : 8.0f;  // while a pitch key or button is held
    if (IsKeyDown(KEY_RIGHT_BRACKET)) {
        input.pitchChange_deg += pitchRate_deg_s * frameTime_s;
    }
    if (IsKeyDown(KEY_LEFT_BRACKET)) {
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
    input.toggleClutch = IsKeyPressed(KEY_C);
    input.toggleSupercharger = IsKeyPressed(KEY_U);
    input.toggleSuperchargerGear = IsKeyPressed(KEY_H);
    input.toggleSlowCrank = IsKeyPressed(KEY_N);
    input.togglePause = IsKeyPressed(KEY_P) || IsKeyPressed(KEY_SPACE);
    input.reset = IsKeyPressed(KEY_R);
    if (IsKeyPressed(KEY_E)) {
        input.engineChange = fine ? -1 : 1;
    }
    if (IsKeyPressed(KEY_A)) {
        input.avatarChange = fine ? -1 : 1;
    }

    // The floating dialogs sit above the panel: when they take the mouse the panel sees it nowhere, not pressed.
    const Layout layout = computeLayout(magnetoCount, hasCoolingSystem);
    const auto pointer = GetMousePosition();
    if (console && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) &&
            CheckCollisionPointRec(pointer, layout.dialogButtons[electricDialog])) {
        breakerPanel = !breakerPanel;
        breakerFirstRow = 0;
        cancelInteraction();
        return input;
    }
    if (console && breakerPanel) {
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
    if (!dialogsTookMouse) {
        for (std::size_t dialog = 0; dialog < dialogCount; ++dialog) {
#ifdef ENGINE_VULKAN_VIEW
            if (isWorkshopDialog(dialog) || dialog == electricDialog) continue;
#endif
            if (dialog != editorDialog && dialogAvailable(dialog)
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
    if (desk && shownSettings && shownSettings->editor) {
        if (!dialogsTookMouse && !overDialogButton) {
            readSchematicInput(input);
        }
        draggedLever = -1;
        if (dialogsTookMouse || overDialogButton || !CheckCollisionPointRec(GetMousePosition(), layout.header)) {
            draggingVolume = false;
            return input;
        }
    }
    const Vector2 mouse = dialogsTookMouse ? Vector2{-1e6f, -1e6f} : GetMousePosition();
    const bool mouseDown = !dialogsTookMouse && IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    const bool mousePressed = !dialogsTookMouse && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
    const float wheel = dialogsTookMouse ? 0.0f : GetMouseWheelMove();
    const Rectangle muteArea{layout.muteLamp.x - 11, layout.muteLamp.y - 12, 22, 24};
    const Rectangle& volumeTrack = layout.volumeTrack;
    const Rectangle volumeHit{volumeTrack.x - 5, volumeTrack.y - 9, volumeTrack.width + 10, 22};
    const bool overVolume = CheckCollisionPointRec(mouse, volumeHit);
    const bool overStarter = CheckCollisionPointRec(mouse, starterSwitchHitArea(layout.starterButton));
    const bool overSlowCrank = CheckCollisionPointRec(mouse, labelledLampHitArea(layout.slowCrankLamp));
    const bool overSupercharger =
        superchargerShown && CheckCollisionPointRec(mouse, labelledLampHitArea(layout.superchargerLamp));
    const bool overSuperchargerGear =
        superchargerShown && CheckCollisionPointRec(mouse, labelledLampHitArea(layout.superchargerGearLamp));
    bool hovering = overStarter || overSlowCrank || overSupercharger || overSuperchargerGear
                    || overVolume || CheckCollisionPointRec(mouse, muteArea)
                    || CheckCollisionPointRec(mouse, layout.gearUpButton)
                    || CheckCollisionPointRec(mouse, layout.gearDownButton)
                    || CheckCollisionPointRec(mouse, soundLampHitArea(layout.tipVortexLamp))
                    || CheckCollisionPointRec(mouse, soundLampHitArea(layout.propwashLamp))
                    || CheckCollisionPointRec(mouse, layout.previousEngineButton)
                    || CheckCollisionPointRec(mouse, layout.nextEngineButton)
                    || CheckCollisionPointRec(mouse, layout.audioBufferUpButton)
                    || CheckCollisionPointRec(mouse, layout.audioBufferDownButton)
                    || CheckCollisionPointRec(mouse, layout.audioRateUpButton)
                    || CheckCollisionPointRec(mouse, layout.audioRateDownButton);
    hovering = hovering || overDialogButton
               || (pitchShown && (CheckCollisionPointRec(mouse, layout.pitchCoarseButton)
                                  || CheckCollisionPointRec(mouse, layout.pitchFineButton)));
    if (mousePressed) {
        draggingVolume = overVolume;
        if (CheckCollisionPointRec(mouse, layout.previousEngineButton)) {
            input.engineChange = -1;
        } else if (CheckCollisionPointRec(mouse, layout.nextEngineButton)) {
            input.engineChange = 1;
        }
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
        input.toggleMute = input.toggleMute != CheckCollisionPointRec(mouse, muteArea);
        input.toggleSlowCrank = input.toggleSlowCrank != overSlowCrank;
        input.toggleSupercharger = input.toggleSupercharger != overSupercharger;
        input.toggleSuperchargerGear = input.toggleSuperchargerGear != overSuperchargerGear;
        input.toggleTipVortexSound = input.toggleTipVortexSound
                                     != CheckCollisionPointRec(mouse, soundLampHitArea(layout.tipVortexLamp));
        input.togglePropwashSound = input.togglePropwashSound
                                    != CheckCollisionPointRec(mouse, soundLampHitArea(layout.propwashLamp));
        if (CheckCollisionPointRec(mouse, layout.gearUpButton)) {
            input.gearRatioChange += gearRatioStep;
        } else if (CheckCollisionPointRec(mouse, layout.gearDownButton)) {
            input.gearRatioChange -= gearRatioStep;
        }
        if (CheckCollisionPointRec(mouse, layout.audioBufferUpButton)) {
            input.audioBufferChange += 1;
        } else if (CheckCollisionPointRec(mouse, layout.audioBufferDownButton)) {
            input.audioBufferChange -= 1;
        }
        if (CheckCollisionPointRec(mouse, layout.audioRateUpButton)) {
            input.audioSampleRateChange += 1;
        } else if (CheckCollisionPointRec(mouse, layout.audioRateDownButton)) {
            input.audioSampleRateChange -= 1;
        }
    }
    if (CheckCollisionPointRec(mouse, layout.audioBufferPlate)) {
        input.audioBufferChange += int(std::round(wheel));
    }
    if (CheckCollisionPointRec(mouse, layout.audioRatePlate)) {
        input.audioSampleRateChange += int(std::round(wheel));
    }
    if (pitchShown) {
        if (mouseDown && CheckCollisionPointRec(mouse, layout.pitchCoarseButton)) {
            input.pitchChange_deg += pitchRate_deg_s * frameTime_s;
        } else if (mouseDown && CheckCollisionPointRec(mouse, layout.pitchFineButton)) {
            input.pitchChange_deg -= pitchRate_deg_s * frameTime_s;
        }
        if (CheckCollisionPointRec(mouse, layout.pitchPlate)) {
            input.pitchChange_deg += wheel;
        }
    }
    if (CheckCollisionPointRec(mouse, gearSelectorArea(layout))) {
        input.gearRatioChange += gearRatioStep * std::round(wheel);
    }
    if (!mouseDown) {
        draggedLever = -1;
        draggingVolume = false;
    }
    if (draggedLever >= 0) {
        const Rectangle& slot = layout.leverSlots[std::size_t(draggedLever)];
        const float position = std::clamp(1 - (mouse.y - slot.y) / slot.height, 0.0f, 1.0f);
        (draggedLever == 0 ? input.throttlePosition : draggedLever == 1 ? input.mixturePosition
                                                                       : input.radiatorPosition) = position;
    }
    if (draggingVolume) {
        input.volumePosition = std::clamp((mouse.x - volumeTrack.x) / volumeTrack.width, 0.0f, 1.0f);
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
    SetMouseCursor(hovering || draggedLever >= 0 || draggingVolume ? MOUSE_CURSOR_POINTING_HAND : MOUSE_CURSOR_DEFAULT);
    return input;
}

void GUI::update(const EngineDashboardData& data, float seconds) {
    shownSettings = data.viewSettings;
    setEditorOpen(shownSettings && shownSettings->editor);
    shownRanges = data.viewRanges;
    shownAvatarName = data.avatarName;
    shownElectrics = data.electrics;
    shownEditor = data.editor;
    pitchShown = data.propellerPitch.has_value();
    superchargerShown = data.supercharger.has_value();

    // History of the strip charts; a jump back in time means the engine was reset.
    if (!history.empty() && data.simulatedTime_s < history.back().time_s) {
        history.clear();
    }
    if (history.empty() || data.simulatedTime_s > history.back().time_s) {
        history.push_back({data.simulatedTime_s, data.crankshaftRPM, data.propellerRPM, data.manifoldPressure_kPa,
                           data.power_kW, data.fuelFlow_kg_h, data.exhaustTemperature_K,
                           data.cylinderHeadTemperature_K, data.oilTemperature_K, data.coolantTemperature_K});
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
        mixtureCut ? 20.0f : airFuelRatio, data.exhaustTemperature_K, data.cylinderHeadTemperature_K,
        data.oilTemperature_K, data.coolantTemperature_K,
        data.supercharger ? data.supercharger->interstagePressure_kPa : 0.0f, blowerRPM};
    const float needleResponse = std::min(1.0f, seconds * 10);
    for (std::size_t needle = 0; needle < needles.size(); ++needle) {
        const float target = std::isfinite(needleTargets[needle]) ? needleTargets[needle] : 0.0f;
        needles[needle] = needlesPrimed ? needles[needle] + (target - needles[needle]) * needleResponse : target;
    }
    needlesPrimed = true;
}

void GUI::draw(const EngineDashboardData& data, bool desk, bool active) {
    const Layout layout = computeLayout(data.magnetosEnabled.size(), data.hasCoolingSystem);
    const float width = float(GetScreenWidth());
    const float height = float(GetScreenHeight());

#ifndef ENGINE_VULKAN_VIEW
    BeginDrawing();
    ClearBackground(panelColor);
    drawTiled(crackleTexture, {0, 0, width, height}, 0.08f);
    drawTiled(grainTexture, {0, 0, width, height}, 0.03f);
#else
    if (!desk && breakerPanel) {
        drawBreakerPanel(data);
        return;
    }
    ClearBackground(desk ? blueprintPaper : panelColor);
    if (desk) {
        for (int x = 0; x < int(width); x += 24) DrawLine(x, 0, x, int(height), Fade(blueprintInk, x % 120 ? 0.20f : 0.40f));
        for (int y = 0; y < int(height); y += 24) DrawLine(0, y, int(width), y, Fade(blueprintInk, y % 120 ? 0.20f : 0.40f));
        DrawRectangleLinesEx({8, 8, width - 16, height - 16}, 2, blueprintInk);
        drawText("DRAWING 01 / POWERPLANT & SYSTEMS", width - 20, height - 25, 14, blueprintInk, Align::right);
        if (!data.schematicScene) {
            drawText("DESIGN OFFICE", width / 2, height / 2 - 24, 44, blueprintInk, Align::center);
            drawText("ENABLE EDITOR TO OPEN THE ENGINE BLUEPRINT", width / 2, height / 2 + 28, 18, blueprintInk, Align::center);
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
    // Header: engine selector, status, drum counter and audio controls
    {
        const Rectangle& header = layout.header;
        drawPlate(header);
        const Rectangle& nameplate = layout.nameplate;
        DrawRectangleRec({nameplate.x + 2, nameplate.y + 3, nameplate.width, nameplate.height}, Fade(BLACK, 0.4f));
        DrawRectangleRec(nameplate, brass);
        DrawRectangleRec({nameplate.x, nameplate.y, nameplate.width, 2}, brassLight);
        DrawRectangleRec({nameplate.x, nameplate.y + nameplate.height - 2, nameplate.width, 2}, brassDark);
        const float nameWidth = layout.nextEngineButton.x - layout.previousEngineButton.x
                                - layout.previousEngineButton.width - 8;
        const float nameSize = textWidth(data.engineName.c_str(), 20) <= nameWidth ? 20.0f : 10.0f;
        drawStamped(data.engineName.c_str(), nameplate.x + nameplate.width / 2,
                    nameplate.y + nameplate.height / 2 - nameSize / 2, nameSize, Align::center);
        drawScrew({nameplate.x + 8, nameplate.y + nameplate.height / 2}, 3);
        drawScrew({nameplate.x + nameplate.width - 8, nameplate.y + nameplate.height / 2}, 3);
        drawSideArrowButton(layout.previousEngineButton, false, isPressedOver(layout.previousEngineButton));
        drawSideArrowButton(layout.nextEngineButton, true, isPressedOver(layout.nextEngineButton));
        float messageLeft = nameplate.x + nameplate.width + 20;
        const float rowMiddle = layout.audioBufferPlate.y + layout.audioBufferPlate.height / 2;
        for (std::size_t dialog = 0; dialog < dialogCount; ++dialog) {
#ifdef ENGINE_VULKAN_VIEW
            if (isWorkshopDialog(dialog) || (desk && dialog == electricDialog)) continue;
#endif
            if (dialog != editorDialog && dialogAvailable(dialog)) {
                drawDialogButton(layout.dialogButtons[dialog], dialogCaptions[dialog], dialogs[dialog].open,
                                 isPressedOver(layout.dialogButtons[dialog]));
            }
        }
        {
            const Rectangle& plate = layout.audioBufferPlate;
            drawInsetPlate(plate, "BUFFER");
            const char* bufferText = !data.audioAvailable ? "N/A" : format("%.0f MS", data.audioBuffer_ms);
            drawText(bufferText, layout.audioBufferUpButton.x - 8, rowMiddle - 5, 10, cream, Align::right);
            drawArrowButton(layout.audioBufferUpButton, true, isPressedOver(layout.audioBufferUpButton));
            drawArrowButton(layout.audioBufferDownButton, false, isPressedOver(layout.audioBufferDownButton));
        }
        {
            const Rectangle& plate = layout.audioRatePlate;
            drawInsetPlate(plate, "RATE");
            // Amber while the rate is lowered automatically below the chosen one
            drawText(format(data.audioSampleRateReduced ? "AUTO %.3g KHZ" : "%.3g KHZ", data.audioSampleRate_kHz),
                     layout.audioRateUpButton.x - 8, rowMiddle - 5, 10,
                     data.audioSampleRateReduced ? lampAmber : cream, Align::right);
            drawArrowButton(layout.audioRateUpButton, true, isPressedOver(layout.audioRateUpButton));
            drawArrowButton(layout.audioRateDownButton, false, isPressedOver(layout.audioRateDownButton));
        }
        drawInsetPlate(layout.volumePlate, "VOL");
        const Rectangle& track = layout.volumeTrack;
        DrawRectangleRec(track, engraving);
        const float knobX = track.x + track.width * std::clamp(data.volume, 0.0f, 1.0f);
        DrawRectangleRec({knobX - 3, rowMiddle - 7, 6, 14}, brass);
        drawText(!data.audioAvailable ? "N/A" : format("%.0f%%", data.volume * 100),
                 layout.muteLamp.x - 12, rowMiddle - 5, 10, cream, Align::right);
        drawToggle(layout.muteLamp, data.muted || !data.audioAvailable, 0.55f);

        const float counterLeft = drawCounter(header.x + header.width - 20, nameplate.y + nameplate.height / 2,
                                              data.simulatedTime_s);
        const char* message = data.status.c_str();
        if (data.status.empty() && data.skippedRealTime_s > 0.05) {
            message = format("SLOWER THAN REAL TIME: %.1f S SKIPPED", data.skippedRealTime_s);
        }
        if (message[0] != 0) {
            const float left = messageLeft;
            const float right = counterLeft - 16;
            drawFitted(message, (left + right) / 2, nameplate.y + nameplate.height / 2, right - left, lampAmber,
                       Align::center);
        }
    }

    if (desk && data.schematicScene && data.viewSettings && data.viewSettings->editor) {
        drawSchematic(data, layout.header.y + layout.header.height + 8);
        if (active) drawDialogs(data, desk);
#ifndef ENGINE_VULKAN_VIEW
        EndDrawing();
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
        drawLever(layout.leverSlots[0], data.throttle, {32, 32, 30, 255}, "THROTTLE", "OPEN", "IDLE",
                  format("%3.0f%%", data.throttle * 100));
        drawLever(layout.leverSlots[1], data.mixture, {170, 38, 28, 255}, "MIXTURE", "RICH", "CUT-OFF",
                  format("%3.0f%%", data.mixture * 100));
        if (data.hasCoolingSystem) {
            drawLever(layout.leverSlots[2], data.radiatorOpening, {37, 97, 154, 255}, "COOLANT", "OPEN", "SHUT",
                      format("%3.0f%%", data.radiatorOpening * 100));
        }
        if (pitchShown) {
            /*
                Scale from the fine stop (left) to the coarse stop (right): a mark at the design pitch, an amber
                tick where the buttons have commanded the blades and a brass pointer where the blades are.
            */
            const auto& pitch = *data.propellerPitch;
            drawInsetPlate(layout.pitchPlate, "PITCH");
            const Rectangle& scale = layout.pitchScale;
            const float rowMiddle = scale.y + scale.height / 2;
            const float span_deg = std::max(1e-3f, pitch.coarseStop_deg - pitch.fineStop_deg);
            const auto scaleX = [&](float angle_deg) {
                return scale.x + scale.width * std::clamp((angle_deg - pitch.fineStop_deg) / span_deg, 0.0f, 1.0f);
            };
            DrawRectangleRec(scale, {6, 6, 5, 255});
            DrawRectangleLinesEx({scale.x - 1, scale.y - 1, scale.width + 2, scale.height + 2}, 1, brassDark);
            drawText("F", scale.x - 8, rowMiddle - 4, 8, dimCream, Align::center);
            drawText("C", scale.x + scale.width + 8, rowMiddle - 4, 8, dimCream, Align::center);
            const float designX = scaleX(pitch.design_deg);
            DrawLineEx({designX, scale.y + scale.height + 3}, {designX, scale.y + scale.height + 7}, 1, dimCream);
            const float commandedX = scaleX(pitch.commanded_deg);
            DrawLineEx({commandedX, scale.y - 7}, {commandedX, scale.y - 2}, 2, lampAmber);
            const float bladeX = scaleX(pitch.bladeAngle_deg);
            const Rectangle pointer{bladeX - 3, rowMiddle - 8, 6, 16};
            DrawRectangleRec({pointer.x + 1, pointer.y + 2, pointer.width, pointer.height}, Fade(BLACK, 0.5f));
            DrawRectangleRec(pointer, brass);
            DrawRectangleRec({pointer.x, pointer.y, pointer.width, 2}, brassLight);
            drawText(format("%.1f DEG", pitch.bladeAngle_deg), layout.pitchCoarseButton.x - 8, rowMiddle - 5, 10,
                     cream, Align::right);
            drawArrowButton(layout.pitchCoarseButton, true, isPressedOver(layout.pitchCoarseButton));
            drawArrowButton(layout.pitchFineButton, false, isPressedOver(layout.pitchFineButton));
        }
    }

    // Tachometer
    {
        const Rectangle& plate = layout.tachPlate;
        drawPlate(plate);
        const float radius = std::min(plate.width, plate.height) / 2 - 22;
        drawTachometer({plate.x + plate.width / 2, plate.y + plate.height / 2}, radius, data.ranges,
                       data.crankshaftRPM, data.propellerRPM, needles[0], needles[1]);
        drawGearSelector(layout, data.gearRatio);
        drawFuelGauge(layout, data.fuelReserve_kg, data.fuelCapacity_kg);
        drawPropellerSoundSwitches(layout, data.tipVortexSound, data.propwashSound);
        drawLamp(layout.overspeedLamp, lampRadius, lampRed, data.overspeed);
        drawEngraved("OVERSPEED", layout.overspeedLamp.x + 14, layout.overspeedLamp.y - 5, 10, cream);
    }

    // Magneto switches, starter, clutch and pause lamps
    {
        const Rectangle& plate = layout.switchPlate;
        drawPlate(plate);
        drawEngraved("MAGNETOS", plate.x + 18, plate.y + 8, 10, cream);
        drawEngraved("ON", plate.x + 18, plate.y + 26, 10, dimCream);
        drawEngraved("OFF", plate.x + 18, plate.y + 56, 10, dimCream);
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
            drawEngraved("STARTER", layout.starterButton.x + 26, layout.starterButton.y - 5, 10, cream);
        }
        drawLamp(layout.clutchLamp, lampRadius, lampGreen, data.clutchEngaged);
        drawEngraved("CLUTCH", layout.clutchLamp.x + 16, layout.clutchLamp.y - 5, 10, cream);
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
                      {.minimum = 8, .maximum = 20, .majorStep = 2, .minorDivisions = 2, .greenFrom = 12,
                       .greenTo = 16},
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
            drawGauge(c, r, "OIL TEMP", "K x100",
                      {.minimum = 200, .maximum = 500, .majorStep = 100, .minorDivisions = 4, .labelDivisor = 100,
                       .greenFrom = 340, .greenTo = 390, .redFrom = 400},
                      needles[8], format("%.0f K", data.oilTemperature_K));
            drawText(format("%.0f KPA", data.oilPressure_kPa), c.x, c.y + r * 0.6f + 9, 10, dimCream, Align::center);
        });
        gauges.push_back([&](Vector2 c, float r) {
            if (!data.hasCoolingSystem) {
                drawBlank(c, r, "AIR COOLED", "NO COOLANT");
                return;
            }
            drawGauge(c, r, "COOLANT", "K x100",
                      {.minimum = 200, .maximum = 500, .majorStep = 100, .minorDivisions = 4, .labelDivisor = 100,
                       .greenFrom = 340, .greenTo = 380, .redFrom = 390},
                      needles[9], format("%.0f K", data.coolantTemperature_K));
            drawText(format(data.coolantBoiling ? "BOIL %.1f L/MIN" : "RAD %.1f L/MIN", data.radiatorFlow_m3_s * 60000),
                     c.x, c.y + r * 0.6f + 9, 10, data.coolantBoiling ? RED : dimCream, Align::center);
        });
        if (boosted) {
            gauges.push_back([&](Vector2 c, float r) {
                drawGauge(c, r, "INTERSTAGE", "KPA",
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
            toggle(layout.superchargerLamp, blower.engaged, "BLOWER CLUTCH");
            toggle(layout.superchargerGearLamp, blower.highGear, blower.highGear ? "F.S. GEAR" : "M.S. GEAR");
            lamp(layout.superchargerSlipLamp, lampRed, blower.slipping, "CLUTCH SLIP");
            const float textLeft = layout.superchargerSlipLamp.x + 120;
            drawFitted(format("EYE %.0f  INTER %.0f  DELIVERY %.0f KPA  %.0f KW", blower.inletPressure_kPa,
                              blower.interstagePressure_kPa, blower.deliveryPressure_kPa, blower.power_kW),
                       textLeft, layout.superchargerSlipLamp.y, plate.x + plate.width - 16 - textLeft, dimCream,
                       Align::left);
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
                 "[V] MUTE   [T/W] TIP VORTEX/PROPWASH SOUND   [G] GEAR RATIO   [B] AUDIO BUFFER",
                 textLeft, footer.y + 8, 10, cream);
        drawText("[K] AUDIO RATE   [ [ / ] ] PROP PITCH   [S/D] STARTER WIND/ENG   [M] ALL MAGNETOS   [1-9] ONE MAGNETO   [C] CLUTCH   [U/H] BLOWER/GEAR   [N] SLOW CRANK   "
                 "[P/SPACE] PAUSE   [R] RESET   [E] ENGINE   [A] AVATAR   [ESC] QUIT   MOUSE: DRAG LEVERS, CLICK SWITCHES",
                 textLeft, footer.y + 23, 10, cream);
    }
    if (active) drawDialogs(data, desk);
#ifndef ENGINE_VULKAN_VIEW
    EndDrawing();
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
        return {schematicLeft + float(i) * 137, schematicToggle(top, view_settings::xrayGroupNames.size() - 1).y + 28,
                132, 22};
    }

    Rectangle schematicViewport(float top) {
        const float y = toolboxButton(top, 0).y + 45;
        return {schematicLeft, y, GetScreenWidth() - 3 * schematicLeft - dialogWidth,
                std::max(1.0f, GetScreenHeight() - y - 14)};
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

void GUI::resetSchematic() {
    schematicEdits.erase(schematicEngine);
    schematicDragged.reset();
    schematicRenamed.reset();
    schematicTool.reset();
    toolStart.reset();
    SetExitKey(KEY_ESCAPE);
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
    const bool rightClicked = IsMouseButtonPressed(MOUSE_BUTTON_RIGHT);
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
            cards[i] = position;
            schematicPlacement.include(position);
            schematicEditFor(node).position = position;
        }
        SetMouseCursor(MOUSE_CURSOR_RESIZE_ALL);
        return;
    }
    if (clicked) {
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
                input.viewSettings = settings;
                SetMouseCursor(MOUSE_CURSOR_POINTING_HAND);
                return;
            }
        }
    }
    if (!CheckCollisionPointRec(mouse, viewport)) return;
    const float wheel = GetMouseWheelMove();
    const bool sideways = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    const auto drag = IsMouseButtonDown(MOUSE_BUTTON_MIDDLE) ? GetMouseDelta() : Vector2{};
    schematicScrollX = std::clamp(schematicScrollX - drag.x - (sideways ? 70 * wheel : 0), 0.0f,
                                  std::max(0.0f, schematicPlacement.width - viewport.width));
    schematicScrollY = std::clamp(schematicScrollY - drag.y - (!sideways ? 70 * wheel : 0), 0.0f,
                                  std::max(0.0f, schematicPlacement.height - viewport.height));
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
        if (clicked) {
            schematicDragged = i;
            schematicGrab = {mouse.x - card.x, mouse.y - card.y};
        } else if (rightClicked) {
            const auto& label = schematicEditFor(node).label;
            schematicNameDraft = label.empty() ? node.label : label;
            schematicNameSelected = true;
            schematicRenamed = i;
            SetExitKey(KEY_NULL);
        }
        if (clicked || rightClicked) input.schematicSelection = node.part.value_or(PartRef{});
        return;
    }
    SetMouseCursor(MOUSE_CURSOR_DEFAULT);
    if (clicked && !schematicTool) input.schematicSelection = engine_editor::PartRef{};
}

void GUI::drawSchematic(const EngineDashboardData& data, float top) {
    using namespace engine_schematic;
    const auto& scene = *data.schematicScene;
    const auto& groups = data.viewSettings->xrayGroups;
    schematicTop = top;
    const bool engineChanged = data.engineName != schematicEngine;
    const bool rebuilt = engineChanged || scene.layout != schematicLayout;
    if (rebuilt) {
        schematicDragged.reset();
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
                             || link.signal == Signal::wire;
        schematicPhase[i] = std::fmod((integrated ? schematicPhase[i] : 0) + distance, 1.0);
    }
    for (std::size_t g = 0; g < view_settings::xrayGroupNames.size(); ++g) {
        const auto rect = schematicToggle(top, g);
        drawDialogButton(rect, view_settings::xrayGroupNames[g], groups[Group(g)], false);
    }
    for (std::size_t i = 0; i < toolboxButtons.size(); ++i) {
        drawDialogButton(toolboxButton(top, i), toolboxButtons[i].second, schematicTool == toolboxButtons[i].first, false);
    }
    const auto viewport = schematicViewport(top);
    const bool wireTool = schematicTool == engine_editor::Tool::wire;
    drawText(schematicRenamed ? "RENAME  |  ENTER TO SAVE  |  ESC TO CANCEL  |  BLANK RESTORES DEFAULT"
             : schematicTool ? (wireTool ? (toolStart ? "SECOND DEVICE: LEFT SIDE = PIN A, RIGHT SIDE = PIN B"
                                                       : "FIRST DEVICE: LEFT SIDE = PIN A, RIGHT SIDE = PIN B")
                                        : (toolStart ? "SELECT THE SECOND PIPE TAP" : "SELECT THE FIRST PIPE TAP"))
                             : "DRAG TO MOVE  |  RIGHT-CLICK TO RENAME  |  MIDDLE-DRAG OR SCROLL TO PAN",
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
    if (!schematicDragged && (rearranged || data.editorSelection != schematicShownSelection) && data.editorSelection) {
        for (std::size_t i = 0; i < schematicGraph.nodes.size(); ++i) {
            const auto& cell = schematicPlacement.cards[i];
            if (cell && schematicGraph.nodes[i].part == data.editorSelection) {
                const auto y = float((*cell)[1]);
                const auto x = float((*cell)[0]);
                if (y < schematicScrollY || y + cardHeight > schematicScrollY + viewport.height) {
                    schematicScrollY = y - (viewport.height - cardHeight) * 0.5f;
                }
                if (x < schematicScrollX || x + cardWidth > schematicScrollX + viewport.width) {
                    schematicScrollX = x - (viewport.width - cardWidth) * 0.5f;
                }
                break;
            }
        }
    }
    schematicShownSelection = data.editorSelection;
    const float maxScroll = std::max(0.0f, schematicPlacement.height - viewport.height);
    const float maxSide = std::max(0.0f, schematicPlacement.width - viewport.width);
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
        const float thumb = std::max(10.0f, viewport.width * viewport.width / schematicPlacement.width);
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
        const auto crank = series(&HistoryPoint::crankshaftRPM, phosphor, "ENGINE");
        const auto prop = series(&HistoryPoint::propellerRPM, amberPhosphor, "PROP");
        drawChart(nextArea(), "SPEED RPM", now_s, 0, data.ranges.tachometerMaximum_rpm * 0.8f, {&crank, &prop});
    }
    {
        const auto pressure = series(&HistoryPoint::manifoldPressure_kPa, phosphor, "MANIFOLD");
        drawChart(nextArea(), "PRESSURE KPA", now_s, 0, 120, {&pressure});
    }
    {
        const auto power = series(&HistoryPoint::power_kW, phosphor, "POWER KW");
        const auto fuel = series(&HistoryPoint::fuelFlow_kg_h, amberPhosphor, "FUEL KG/H");
        drawChart(nextArea(), "OUTPUT", now_s, 0,
                  std::max(data.ranges.powerMaximum_kW, data.ranges.fuelFlowMaximum_kg_h) / 2, {&power, &fuel});
    }
    {
        const auto exhaust = series(&HistoryPoint::exhaustTemperature_K, phosphor, "EXHAUST GAS");
        const auto head = series(&HistoryPoint::cylinderHeadTemperature_K, amberPhosphor, "CYL. HEAD");
        const auto oil = series(&HistoryPoint::oilTemperature_K, cream, "OIL");
        const auto coolant = series(&HistoryPoint::coolantTemperature_K, coolantPhosphor, "COOLANT");
        std::vector<const Series*> temperatures{&exhaust, &head};
        if (data.hasLubricationSystem) {
            temperatures.push_back(&oil);
        }
        if (data.hasCoolingSystem) {
            temperatures.push_back(&coolant);
        }
        drawChart(nextArea(), "TEMPERATURE K", now_s, 200, 1000, temperatures);
    }
    drawOscilloscope(nextArea(), data.exhaustPressureWave_kPa, data.exhaustPressureSamplePeriod_s);
    if (data.engineBlockPose) {
        drawEngineBlock(nextArea(), data.engineBlockPose);
    }
}

bool GUI::dialogAvailable(std::size_t dialog) const {
    // The 3D view's dialogs need its settings; the plots window is always there.
    return dialog == plotsDialog || shownSettings.has_value();
}

void GUI::drawBreakerPanel(const EngineDashboardData& data) {
    const float width = float(GetScreenWidth()), height = float(GetScreenHeight());
    ClearBackground(panelColor);
    drawPlate({10, 10, width - 20, height - 20});
    const auto layout = computeLayout(data.magnetosEnabled.size(), data.hasCoolingSystem);
    const auto back = layout.dialogButtons[electricDialog];
    drawDialogButton(back, "RETURN", true, IsMouseButtonDown(MOUSE_BUTTON_LEFT) &&
                                          CheckCollisionPointRec(GetMousePosition(), back));
    drawText("ELECTRICAL SWITCHBOARD", width / 2, 74, 29, cream, Align::center);
    drawText("CIRCUIT BREAKERS / LOADS AND SUPPLY", width / 2, 113, 15, dimCream, Align::center);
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
    if (totalRows > rows) drawText("SCROLL FOR MORE CIRCUITS", width / 2, height - 27, 12, dimCream, Align::center);
}

#ifdef ENGINE_VULKAN_VIEW
void GUI::toggleWorkshopMenu(WorkshopMenu menu) {
    cancelInteraction();
    auto& state = dialogs[std::size_t(menu)];
    const bool opening = !state.open;
    for (std::size_t i = 0; i < electricDialog; ++i) {
        dialogs[i].open = false;
        std::erase(dialogOrder, Dialog(i));
    }
    state.open = opening;
    if (opening) dialogOrder.push_back(Dialog(menu));
}

bool GUI::workshopMenuOpen(WorkshopMenu menu) const { return dialogs[std::size_t(menu)].open; }
bool GUI::readWorkshopMenus(EngineControlInput& input) { return readDialogInput(input, false, true); }
void GUI::drawWorkshopMenus(const EngineDashboardData& data) { drawDialogs(data, false, true); }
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
        const float stateWidth = dialogWidthOf(dialog);
        if (state.open && !state.placed) {
            // Cascaded along the right side, below the header
            state.x = width - stateWidth - 30 - 30 * float(dialog);
            state.y = margin + headerHeight + margin + 20 + 30 * float(dialog % 6);
            state.placed = true;
        }
        if (dialog == std::size_t(Dialog::editor) && state.open && shownSettings && shownSettings->editor) {
            const auto graph = schematicViewport(schematicTop);
            state.x = graph.x + graph.width + schematicLeft;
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
        control.set(settings, input, value);
        if (shownSettings) {
            input.viewSettings = settings;
            shownSettings = settings;
        }
    };
    if (draggedDialog >= 0 && inLayer(std::size_t(draggedDialog))) {
        auto& state = dialogs[std::size_t(draggedDialog)];
        state.x = std::clamp(mouse.x - dragOffsetX, 0.0f,
                             std::max(0.0f, width - dialogWidthOf(std::size_t(draggedDialog))));
        state.y = std::clamp(mouse.y - dragOffsetY, 0.0f, std::max(0.0f, height - dialogTitleHeight));
        return true;
    }
    if (activeControl >= 0 && inLayer(std::size_t(activeDialog))) {
        const auto& state = dialogs[std::size_t(activeDialog)];
        const auto controls =
            dialogControls(std::size_t(activeDialog), settings, shownRanges, shownAvatarName, shownElectrics,
                           shownEditor);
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
            dialogControls(dialog, settings, shownRanges, shownAvatarName, shownElectrics, shownEditor);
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
                    const float step = 0.02f * (control.maximum - control.minimum);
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
                                             data.avatarName, data.electrics, data.editor);
        const Rectangle area = dialogArea(index, state.x, state.y, controls.size());
        DrawRectangleRec({area.x + 6, area.y + 8, area.width, area.height}, Fade(BLACK, 0.35f));
        drawPlate(area);
        // Title strip and the close button
        const Rectangle title{area.x + 16, area.y + 4, area.width - 32, dialogTitleHeight - 6};
        DrawRectangleRec(title, {18, 18, 16, 255});
        DrawRectangleLinesEx(title, 1, brassDark);
        drawEngraved(dialogTitles[index], title.x + 8, title.y + title.height / 2 - 5, 10,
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
        if (index == plotsDialog) {
            const float top = area.y + dialogTitleHeight + 6;
            drawPlots(area.x + 12, top, area.width - 24, area.y + area.height - 10 - top, data);
            continue;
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
