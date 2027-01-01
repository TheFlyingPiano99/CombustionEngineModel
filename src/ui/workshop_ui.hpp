#pragma once

#include <array>
#include <cstddef>
#include <vector>
#include "ui/primitives.hpp"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

namespace SimulatorSandbox {

enum { MOUSE_CURSOR_DEFAULT, MOUSE_CURSOR_POINTING_HAND, MOUSE_CURSOR_RESIZE_ALL };

namespace workshop_ui {
    constexpr int width = 1280;
    constexpr int height = 800;

    struct Vertex {
        Vector3 position;
        Color color;
    };

    struct Input {
        Vector2 mouse{-1000000, -1000000};
        Vector2 delta{};
        float wheel{};
        float seconds{};
        std::array<bool, 512> keys{}, pressed{}, repeated{};
        std::array<bool, 3> buttons{}, clicked{};
        std::vector<int> characters;
        std::size_t nextCharacter{};
        bool escapeReserved{};
        int cursor = MOUSE_CURSOR_DEFAULT;
    };

    struct Canvas {
        std::vector<Vertex> vertices;
        Rectangle bounds{}, clip{};
        bool additive{};
        void start(float w, float h);
    };

    // The panel's existing immediate-mode drawing and input are scoped to the calling frame.
    class Frame {
    public:
        Frame(Canvas& canvas, Input& input);
        ~Frame();
        Frame(const Frame&) = delete;
        Frame& operator=(const Frame&) = delete;

    private:
        Canvas* previousCanvas;
        Input* previousInput;
    };

    int screenWidth();
    int screenHeight();
    float frameTime();
    Vector2 mousePosition();
    Vector2 mouseDelta();
    float mouseWheel();
    bool keyDown(int key);
    bool keyPressed(int key);
    bool keyRepeated(int key);
    bool buttonDown(int button);
    bool buttonPressed(int button);
    int readCharacter();
    void exitKey(int key);
    void cursor(int shape);

    void scissor(int x, int y, int w, int h);
    void endScissor();
    void blend(int mode);
    void endBlend();
    void clear(Color color);
    void rectangle(Rectangle r, Color color);
    void border(Rectangle r, float thickness, Color color);
    void rounded(Rectangle r, float roundness, int segments, Color color);
    void gradientV(int x, int y, int w, int h, Color top, Color bottom);
    void gradientH(int x, int y, int w, int h, Color left, Color right);
    void line(Vector2 a, Vector2 b, float thickness, Color color);
    void lineV(Vector2 a, Vector2 b, Color color);
    void lineXY(int x1, int y1, int x2, int y2, Color color);
    void spline(const Vector2* points, int count, float thickness, Color color);
    void triangle(Vector2 a, Vector2 b, Vector2 c, Color color);
    void triangleLines(Vector2 a, Vector2 b, Vector2 c, Color color);
    void ring(Vector2 center, float inner, float outer, float start, float end, int segments, Color color);
    void sector(Vector2 center, float radius, float start, float end, int segments, Color color);
    void circle(Vector2 center, float radius, Color color);
    void circleLines(int x, int y, float radius, Color color);
    void ellipse(int x, int y, float rx, float ry, Color color);
    void ellipseLines(int x, int y, float rx, float ry, Color color);
    void polygon(Vector2 center, int sides, float radius, float rotation, Color color);
    float textWidth(const char* text, float size);
    void text(const char* text, Vector2 position, float size, Color color);
}

} // namespace SimulatorSandbox
