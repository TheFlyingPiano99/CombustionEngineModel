#include "gui.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <stdexcept>
#include <raylib.h>

namespace {
    constexpr double historyWindow_s = 30.0;

    constexpr Color background{18, 20, 26, 255};
    constexpr Color panel{32, 36, 46, 255};
    constexpr Color grid{58, 64, 80, 255};
    constexpr Color text{220, 224, 232, 255};
    constexpr Color dimText{140, 148, 164, 255};
    constexpr Color rpmColor{90, 200, 250, 255};
    constexpr Color propColor{250, 210, 90, 255};
    constexpr Color pressureColor{150, 230, 120, 255};
    constexpr Color powerColor{250, 150, 70, 255};
    constexpr Color fuelColor{200, 130, 250, 255};
    constexpr Color exhaustColor{250, 90, 80, 255};
    constexpr Color headColor{250, 180, 140, 255};
    constexpr Color good{80, 210, 110, 255};
    constexpr Color off{110, 40, 40, 255};
    constexpr Color warning{250, 190, 60, 255};

    bool windowOpen = false;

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

    void drawPanel(Rectangle area) {
        DrawRectangleRounded(area, 0.04f, 6, panel);
    }

    Vector2 onCircle(Vector2 center, float radius, float angle_deg) {
        const float a = angle_deg * DEG2RAD;
        return {center.x + radius * std::cos(a), center.y + radius * std::sin(a)};
    }

    // 270 degree dial from the bottom left (minimum) clockwise to the bottom right (maximum).
    float dialAngle(float value, float maximum) {
        return 135.0f + 270.0f * std::clamp(value / maximum, 0.0f, 1.0f);
    }

    void drawTachometer(Vector2 center, float radius, float rpm, float propellerRpm) {
        constexpr float maximum = 2500;
        constexpr float redLine = 2000;
        DrawCircleV(center, radius, panel);
        DrawRing(center, radius - 10, radius - 4, dialAngle(0, maximum), dialAngle(redLine, maximum), 64, grid);
        DrawRing(center, radius - 10, radius - 4, dialAngle(redLine, maximum), dialAngle(maximum, maximum), 32,
                 exhaustColor);
        for (int tick = 0; tick <= 25; ++tick) {
            const float angle = dialAngle(float(tick) * 100, maximum);
            const bool major = tick % 5 == 0;
            DrawLineEx(onCircle(center, radius - (major ? 26.0f : 18.0f), angle), onCircle(center, radius - 10, angle),
                       major ? 3.0f : 1.5f, text);
            if (major) {
                const char* label = format("%d", tick / 5 * 5);
                const Vector2 position = onCircle(center, radius - 44, angle);
                DrawText(label, int(position.x) - MeasureText(label, 18) / 2, int(position.y) - 9, 18, text);
            }
        }
        DrawText("x100 RPM", int(center.x) - MeasureText("x100 RPM", 14) / 2, int(center.y + radius * 0.35f), 14,
                 dimText);
        const char* value = format("%.0f", wholeForDisplay(rpm));
        DrawText(value, int(center.x) - MeasureText(value, 28) / 2, int(center.y + radius * 0.55f), 28, rpmColor);
        DrawLineEx(center, onCircle(center, radius - 30, dialAngle(propellerRpm, maximum)), 2.0f, propColor);
        DrawLineEx(center, onCircle(center, radius - 22, dialAngle(rpm, maximum)), 4.0f, rpmColor);
        DrawCircleV(center, 8, text);
    }

    void drawBar(float x, float y, float width, const char* label, float fraction, Color color) {
        DrawText(label, int(x), int(y), 18, text);
        const Rectangle bar{x + 90, y, width - 150, 18};
        DrawRectangleRec(bar, grid);
        DrawRectangleRec({bar.x, bar.y, bar.width * std::clamp(fraction, 0.0f, 1.0f), bar.height}, color);
        DrawText(format("%3.0f %%", fraction * 100), int(bar.x + bar.width + 10), int(y), 18, text);
    }

    void drawIndicator(float x, float y, const char* label, bool active, Color activeColor) {
        const int width = MeasureText(label, 16) + 16;
        DrawRectangleRounded({x, y, float(width), 24}, 0.3f, 4, active ? activeColor : grid);
        DrawText(label, int(x) + 8, int(y) + 4, 16, active ? background : dimText);
    }

    struct Series {
        std::vector<Vector2> values;   // (time since the start of the chart window, value)
        Color color;
        const char* label;
    };

    // Strip chart of the last historyWindow_s; the vertical range grows to fit the data.
    void drawChart(Rectangle area, const char* title, double now_s, float minimum, float defaultMaximum,
                   std::initializer_list<const Series*> series) {
        drawPanel(area);
        const Rectangle plot{area.x + 56, area.y + 26, area.width - 70, area.height - 36};
        float maximum = defaultMaximum;
        for (const auto* s : series) {
            for (const auto& point : s->values) {
                maximum = std::max(maximum, point.y * 1.1f);
            }
        }
        DrawText(title, int(area.x) + 10, int(area.y) + 6, 16, text);
        float labelX = area.x + 20 + float(MeasureText(title, 16));
        for (const auto* s : series) {
            DrawText(s->label, int(labelX), int(area.y) + 6, 16, s->color);
            labelX += float(MeasureText(s->label, 16)) + 14;
        }
        for (int line = 0; line <= 4; ++line) {
            const float y = plot.y + plot.height * float(line) / 4;
            DrawLineEx({plot.x, y}, {plot.x + plot.width, y}, 1, grid);
            DrawText(format("%.0f", maximum - (maximum - minimum) * float(line) / 4), int(area.x) + 6, int(y) - 6, 12,
                     dimText);
        }
        const double start_s = now_s - historyWindow_s;
        for (double t = std::ceil(start_s / 5) * 5; t <= now_s; t += 5) {
            const float x = plot.x + plot.width * float((t - start_s) / historyWindow_s);
            DrawLineEx({x, plot.y}, {x, plot.y + plot.height}, 1, grid);
        }
        std::vector<Vector2> points;
        for (const auto* s : series) {
            points.clear();
            for (const auto& value : s->values) {
                const float fx = value.x / float(historyWindow_s);
                const float fy = std::clamp((value.y - minimum) / (maximum - minimum), 0.0f, 1.0f);
                points.push_back({plot.x + plot.width * fx, plot.y + plot.height * (1 - fy)});
            }
            if (points.size() >= 2) {
                DrawLineStrip(points.data(), int(points.size()), s->color);
            }
        }
    }

    // Min/max envelope per pixel column, so every pressure pulse stays visible at any zoom.
    void drawOscilloscope(Rectangle area, const std::vector<float>& wave, double samplePeriod_s) {
        drawPanel(area);
        const double window_ms = double(wave.size()) * samplePeriod_s * 1000;
        DrawText(format("Exhaust pressure, last %.0f ms (what you hear)", window_ms), int(area.x) + 10,
                 int(area.y) + 6, 16, text);
        const Rectangle plot{area.x + 56, area.y + 26, area.width - 70, area.height - 36};
        DrawRectangleLinesEx(plot, 1, grid);
        if (wave.size() < 2) {
            return;
        }
        const auto [low, high] = std::minmax_element(wave.begin(), wave.end());
        const float span = std::max(*high - *low, 0.5f);
        const float bottom = *low - span * 0.05f;
        const float range = span * 1.1f;
        DrawText(format("%.1f", bottom + range), int(area.x) + 6, int(plot.y) - 6, 12, dimText);
        DrawText(format("%.1f", bottom), int(area.x) + 6, int(plot.y + plot.height) - 6, 12, dimText);
        DrawText("kPa", int(area.x) + 6, int(plot.y + plot.height / 2) - 6, 12, dimText);
        const int columns = std::max(1, int(plot.width));
        for (int column = 0; column < columns; ++column) {
            const std::size_t first = wave.size() * std::size_t(column) / std::size_t(columns);
            const std::size_t last = std::max(first + 1, wave.size() * std::size_t(column + 1) / std::size_t(columns));
            const auto [minimum, maximum] = std::minmax_element(wave.begin() + first,
                                                                wave.begin() + std::min(last, wave.size()));
            const float yLow = plot.y + plot.height * (1 - (*minimum - bottom) / range);
            const float yHigh = plot.y + plot.height * (1 - (*maximum - bottom) / range);
            DrawLineEx({plot.x + float(column), yLow}, {plot.x + float(column), yHigh - 1}, 1, pressureColor);
        }
    }
}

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
    SetWindowMinSize(1000, 700);
    SetTargetFPS(60);
    windowOpen = true;
}

GUI::~GUI() {
    CloseWindow();
    windowOpen = false;
}

bool GUI::isOpen() const {
    return !WindowShouldClose();
}

EngineControlInput GUI::readInput(std::size_t magnetoCount) const {
    EngineControlInput input;
    const float frameTime_s = std::min(GetFrameTime(), 0.1f);
    const bool fine = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    const float throttleRate = fine ? 0.1f : 0.5f;     // per second while the key is held
    const float mixtureRate = fine ? 0.05f : 0.25f;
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
    input.starterHeld = IsKeyDown(KEY_S);
    for (std::size_t magneto = 0; magneto < std::min<std::size_t>(magnetoCount, 9); ++magneto) {
        if (IsKeyPressed(KeyboardKey(KEY_ONE + int(magneto)))) {
            input.toggledMagnetos.push_back(magneto);
        }
    }
    input.toggleAllMagnetos = IsKeyPressed(KEY_M);
    input.toggleClutch = IsKeyPressed(KEY_C);
    input.togglePause = IsKeyPressed(KEY_P) || IsKeyPressed(KEY_SPACE);
    input.reset = IsKeyPressed(KEY_R);
    return input;
}

void GUI::draw(const EngineDashboardData& data) {
    // History of the strip charts; a jump back in time means the engine was reset.
    if (!history.empty() && data.simulatedTime_s < history.back().time_s) {
        history.clear();
    }
    if (history.empty() || data.simulatedTime_s > history.back().time_s) {
        history.push_back({data.simulatedTime_s, data.crankshaftRPM, data.propellerRPM, data.manifoldPressure_kPa,
                           data.power_kW, data.fuelFlow_kg_h, data.exhaustTemperature_K,
                           data.cylinderHeadTemperature_K});
    }
    while (!history.empty() && history.front().time_s < data.simulatedTime_s - historyWindow_s) {
        history.pop_front();
    }
    const auto series = [&](float HistoryPoint::*member, Color color, const char* label) {
        Series s{{}, color, label};
        s.values.reserve(history.size());
        for (const auto& point : history) {
            s.values.push_back({float(point.time_s - (data.simulatedTime_s - historyWindow_s)), point.*member});
        }
        return s;
    };

    const float width = float(GetScreenWidth());
    const float height = float(GetScreenHeight());
    constexpr float margin = 14;
    constexpr float headerHeight = 34;
    constexpr float footerHeight = 62;
    constexpr float leftWidth = 400;

    BeginDrawing();
    ClearBackground(background);

    // Header
    DrawText("V8 aircraft engine", int(margin), 10, 22, text);
    const char* timeText = format("Simulated time %.1f s", data.simulatedTime_s);
    DrawText(timeText, int(width - margin) - MeasureText(timeText, 18), 12, 18, dimText);
    if (data.skippedRealTime_s > 0.05) {
        const char* lagText = format("Slower than real time: %.1f s skipped", data.skippedRealTime_s);
        DrawText(lagText, int(width / 2) - MeasureText(lagText, 18) / 2, 12, 18, warning);
    }

    // Left column: tachometer, readouts and controls
    const float top = headerHeight + margin;
    const Rectangle left{margin, top, leftWidth, height - top - footerHeight - margin};
    drawPanel(left);
    const float radius = std::min(140.0f, left.height * 0.2f);
    drawTachometer({left.x + leftWidth / 2, left.y + radius + 12}, radius, data.crankshaftRPM, data.propellerRPM);

    float y = left.y + 2 * radius + 30;
    const auto readout = [&](const char* label, const char* value, Color color) {
        DrawText(label, int(left.x) + 16, int(y), 18, dimText);
        DrawText(value, int(left.x + leftWidth) - 16 - MeasureText(value, 18), int(y), 18, color);
        y += 23;
    };
    readout("Propeller", format("%.0f rpm", wholeForDisplay(data.propellerRPM)), propColor);
    readout("Manifold pressure", format("%.1f kPa", data.manifoldPressure_kPa), pressureColor);
    readout("Propeller power", format("%.1f kW  (%.0f hp)", data.power_kW, data.power_kW / 0.7457f), powerColor);
    readout("Fuel flow", format("%.1f kg/h", data.fuelFlow_kg_h), fuelColor);
    readout("Air-fuel ratio", data.airFuelRatio > 0 ? format("%.1f", data.airFuelRatio) : "cut-off", fuelColor);
    readout("Exhaust gas temp.", format("%.0f K", data.exhaustTemperature_K), exhaustColor);
    readout("Cylinder head temp.", format("%.0f K", data.cylinderHeadTemperature_K), headColor);

    y += 8;
    drawBar(left.x + 16, y, leftWidth - 32, "Throttle", data.throttle, rpmColor);
    y += 28;
    drawBar(left.x + 16, y, leftWidth - 32, "Mixture", data.mixture, fuelColor);
    y += 34;

    DrawText("Magnetos", int(left.x) + 16, int(y), 18, text);
    for (std::size_t i = 0; i < data.magnetosEnabled.size(); ++i) {
        const Vector2 lamp{left.x + 130 + float(i) * 30, y + 9};
        DrawCircleV(lamp, 11, data.magnetosEnabled[i] ? good : off);
        const char* number = format("%zu", i + 1);
        DrawText(number, int(lamp.x) - MeasureText(number, 14) / 2, int(lamp.y) - 7, 14, background);
    }
    y += 32;

    float x = left.x + 16;
    const auto indicator = [&](const char* label, bool active, Color color) {
        drawIndicator(x, y, label, active, color);
        x += float(MeasureText(label, 16)) + 26;
    };
    indicator("STARTER", data.starterEngaged, warning);
    indicator(data.clutchEngaged ? "CLUTCH IN" : "CLUTCH OUT", data.clutchEngaged, good);
    indicator("PAUSED", data.paused, warning);

    // Right column: strip charts and oscilloscope
    const float rightX = left.x + leftWidth + margin;
    const float rightWidth = width - rightX - margin;
    const float available = height - top - footerHeight - margin;
    const float chartHeight = (available - 4 * margin) * 0.19f;
    const float scopeHeight = available - 4 * margin - 4 * chartHeight;
    float chartY = top;
    const auto nextArea = [&](float areaHeight) {
        const Rectangle area{rightX, chartY, rightWidth, areaHeight};
        chartY += areaHeight + margin;
        return area;
    };
    const double now_s = data.simulatedTime_s;
    {
        const auto crank = series(&HistoryPoint::crankshaftRPM, rpmColor, "crankshaft");
        const auto prop = series(&HistoryPoint::propellerRPM, propColor, "propeller");
        drawChart(nextArea(chartHeight), "Speed [rpm]", now_s, 0, 2000, {&crank, &prop});
    }
    {
        const auto pressure = series(&HistoryPoint::manifoldPressure_kPa, pressureColor, "manifold");
        drawChart(nextArea(chartHeight), "Pressure [kPa]", now_s, 0, 120, {&pressure});
    }
    {
        const auto power = series(&HistoryPoint::power_kW, powerColor, "power [kW]");
        const auto fuel = series(&HistoryPoint::fuelFlow_kg_h, fuelColor, "fuel [kg/h]");
        drawChart(nextArea(chartHeight), "Output", now_s, 0, 100, {&power, &fuel});
    }
    {
        const auto exhaust = series(&HistoryPoint::exhaustTemperature_K, exhaustColor, "exhaust gas");
        const auto head = series(&HistoryPoint::cylinderHeadTemperature_K, headColor, "cylinder head");
        drawChart(nextArea(chartHeight), "Temperature [K]", now_s, 250, 1000, {&exhaust, &head});
    }
    drawOscilloscope(nextArea(scopeHeight), data.exhaustPressureWave_kPa, data.exhaustPressureSamplePeriod_s);

    // Footer: status and key bindings
    const float footerY = height - footerHeight;
    if (!data.status.empty()) {
        DrawText(data.status.c_str(), int(margin), int(footerY), 18, warning);
    }
    DrawText("[Up/Down] throttle  [PgUp/PgDn] full/idle  [Left/Right] mixture  (Shift: fine)  [S] starter (hold)",
             int(margin), int(footerY) + 20, 16, dimText);
    DrawText("[M] all magnetos  [1-9] single magneto  [C] clutch  [P/Space] pause  [R] reset  [Esc] quit",
             int(margin), int(footerY) + 40, 16, dimText);
    EndDrawing();
}
