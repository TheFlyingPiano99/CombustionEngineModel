#include "ui/workshop_ui.hpp"
#include <algorithm>
#include <cmath>
#include <string_view>

namespace workshop_ui {
    namespace {
        thread_local Canvas* canvas = nullptr;
        thread_local Input* input = nullptr;

        Vector2 arc(Vector2 p, float rx, float ry, float angle) {
            return {p.x + rx * std::cos(angle * DEG2RAD), p.y + ry * std::sin(angle * DEG2RAD)};
        }

        Color lerp(Color a, Color b, float t) {
            const auto mix = [t](int x, int y) { return static_cast<unsigned char>(std::lerp(float(x), float(y), t)); };
            return {mix(a.r, b.r), mix(a.g, b.g), mix(a.b, b.b), mix(a.a, b.a)};
        }

        void emit(Vertex a, Vertex b, Vertex c) {
            const auto& clip = canvas->clip;
            const std::array limits{clip.x, clip.x + clip.width, clip.y, clip.y + clip.height};
            const auto code = [&](const Vertex& v) {
                return (v.position.x < limits[0] ? 1 : 0) | (v.position.x > limits[1] ? 2 : 0)
                      | (v.position.y < limits[2] ? 4 : 0) | (v.position.y > limits[3] ? 8 : 0);
            };
            if (clip.width <= 0 || clip.height <= 0 || (code(a) & code(b) & code(c))) return;
            const auto push = [&](Vertex v) {
                v.position.z = canvas->additive ? 1.0f : 0.0f;
                canvas->vertices.push_back(v);
            };
            if (!(code(a) | code(b) | code(c))) {
                push(a); push(b); push(c);
                return;
            }
            // Clip on the flat drawing surface, before it is transformed into the world.
            std::array<Vertex, 8> poly{a, b, c}, clipped{};
            int count = 3;
            for (int side = 0; side < 4 && count; ++side) {
                int n = 0;
                for (int i = 0; i < count; ++i) {
                    const auto& from = poly[i];
                    const auto& to = poly[(i + 1) % count];
                    const bool fromIn = !(code(from) & (1 << side)), toIn = !(code(to) & (1 << side));
                    if (fromIn) clipped[n++] = from;
                    if (fromIn != toIn) {
                        const auto p = from.position, q = to.position;
                        const float t = side < 2 ? (limits[side] - p.x) / (q.x - p.x)
                                                 : (limits[side] - p.y) / (q.y - p.y);
                        clipped[n++] = {{std::lerp(p.x, q.x, t), std::lerp(p.y, q.y, t), 0}, lerp(from.color, to.color, t)};
                    }
                }
                poly.swap(clipped);
                count = n;
            }
            for (int i = 1; i + 1 < count; ++i) {
                push(poly[0]); push(poly[i]); push(poly[i + 1]);
            }
        }

        Vertex vertex(Vector2 p, Color c) { return {{p.x, p.y, 0}, c}; }

        void quad(Vector2 a, Vector2 b, Vector2 c, Vector2 d, Color ca, Color cb, Color cc, Color cd) {
            emit(vertex(a, ca), vertex(b, cb), vertex(c, cc));
            emit(vertex(a, ca), vertex(c, cc), vertex(d, cd));
        }

        // Five columns by seven rows of workshop stencil lettering.
        using Glyph = std::array<unsigned char, 7>;
        constexpr Glyph letters[]{
            {14,17,17,31,17,17,17}, {30,17,17,30,17,17,30}, {14,17,16,16,16,17,14},
            {30,17,17,17,17,17,30}, {31,16,16,30,16,16,31}, {31,16,16,30,16,16,16},
            {14,17,16,23,17,17,15}, {17,17,17,31,17,17,17}, {14,4,4,4,4,4,14},
            {7,2,2,2,18,18,12}, {17,18,20,24,20,18,17}, {16,16,16,16,16,16,31},
            {17,27,21,21,17,17,17}, {17,25,21,19,17,17,17}, {14,17,17,17,17,17,14},
            {30,17,17,30,16,16,16}, {14,17,17,17,21,18,13}, {30,17,17,30,20,18,17},
            {15,16,16,14,1,1,30}, {31,4,4,4,4,4,4}, {17,17,17,17,17,17,14},
            {17,17,17,17,17,10,4}, {17,17,17,21,21,27,17}, {17,17,10,4,10,17,17},
            {17,17,10,4,4,4,4}, {31,1,2,4,8,16,31}
        };
        constexpr Glyph lower[]{
            {0,0,14,1,15,17,15}, {16,16,22,25,17,17,30}, {0,0,14,17,16,17,14},
            {1,1,13,19,17,17,15}, {0,0,14,17,31,16,14}, {6,9,8,28,8,8,8},
            {0,0,15,17,15,1,14}, {16,16,22,25,17,17,17}, {4,0,12,4,4,4,14},
            {2,0,6,2,2,18,12}, {16,16,18,20,24,20,18}, {12,4,4,4,4,4,14},
            {0,0,26,21,21,17,17}, {0,0,22,25,17,17,17}, {0,0,14,17,17,17,14},
            {0,0,30,17,30,16,16}, {0,0,15,17,15,1,1}, {0,0,22,25,16,16,16},
            {0,0,15,16,14,1,30}, {8,8,28,8,8,9,6}, {0,0,17,17,17,19,13},
            {0,0,17,17,17,10,4}, {0,0,17,17,21,21,10}, {0,0,17,10,4,10,17},
            {0,0,17,17,15,1,14}, {0,0,31,2,4,8,31}
        };
        constexpr Glyph digits[]{
            {14,17,19,21,25,17,14}, {4,12,4,4,4,4,14}, {14,17,1,2,4,8,31},
            {30,1,1,14,1,1,30}, {2,6,10,18,31,2,2}, {31,16,16,30,1,1,30},
            {14,16,16,30,17,17,14}, {31,1,2,4,8,8,8}, {14,17,17,14,17,17,14}, {14,17,17,15,1,1,14}
        };
        constexpr Glyph glyph(char c) {
            if (c >= 'A' && c <= 'Z') return letters[c - 'A'];
            if (c >= 'a' && c <= 'z') return lower[c - 'a'];
            if (c >= '0' && c <= '9') return digits[c - '0'];
            switch (c) {
            case ' ': return {};
            case '.': return {0,0,0,0,0,4,4};
            case ',': return {0,0,0,0,0,4,8};
            case ':': return {0,4,4,0,4,4,0};
            case ';': return {0,4,4,0,0,4,8};
            case '-': return {0,0,0,31,0,0,0};
            case '_': return {0,0,0,0,0,0,31};
            case '+': return {0,4,4,31,4,4,0};
            case '=': return {0,0,31,0,31,0,0};
            case '%': return {25,26,2,4,8,11,19};
            case '/': return {1,1,2,4,8,16,16};
            case '\\': return {16,16,8,4,2,1,1};
            case '(': return {2,4,8,8,8,4,2};
            case ')': return {8,4,2,2,2,4,8};
            case '[': return {14,8,8,8,8,8,14};
            case ']': return {14,2,2,2,2,2,14};
            case '<': return {0,2,4,8,4,2,0};
            case '>': return {0,8,4,2,4,8,0};
            case '|': return {4,4,4,4,4,4,4};
            case '!': return {4,4,4,4,4,0,4};
            case '\'': return {4,4,8,0,0,0,0};
            case '"': return {10,10,0,0,0,0,0};
            case '#': return {10,10,31,10,31,10,10};
            case '*': return {0,21,14,31,14,21,0};
            case '&': return {12,18,20,8,21,18,13};
            case '^': return {4,10,17,0,0,0,0};
            case '@': return {14,17,23,21,23,16,14};
            case '$': return {4,15,20,14,5,30,4};
            case '`': return {8,4,0,0,0,0,0};
            case '~': return {0,0,9,22,0,0,0};
            case '{': return {6,4,4,8,4,4,6};
            case '}': return {12,4,4,2,4,4,12};
            default: return {14,17,1,2,4,0,4};
            }
        }
    }

    void Canvas::start(float w, float h) {
        vertices.clear();
        bounds = clip = {0, 0, w, h};
        additive = false;
    }
    Frame::Frame(Canvas& c, Input& i) : previousCanvas(canvas), previousInput(input) {
        canvas = &c;
        input = &i;
    }

    Frame::~Frame() {
        canvas = previousCanvas;
        input = previousInput;
    }

    int screenWidth() { return int(canvas->bounds.width); }
    int screenHeight() { return int(canvas->bounds.height); }
    float frameTime() { return input->seconds; }
    Vector2 mousePosition() { return input->mouse; }
    Vector2 mouseDelta() { return input->delta; }
    float mouseWheel() { return input->wheel; }
    bool keyDown(int k) { return input->keys.at(k); }
    bool keyPressed(int k) { return input->pressed.at(k); }
    bool keyRepeated(int k) { return input->repeated.at(k); }
    bool buttonDown(int b) { return input->buttons.at(b); }
    bool buttonPressed(int b) { return input->clicked.at(b); }
    int readCharacter() {
        return input->nextCharacter < input->characters.size() ? input->characters[input->nextCharacter++] : 0;
    }
    void exitKey(int key) { input->escapeReserved = key == KEY_NULL; }
    void cursor(int shape) { input->cursor = shape; }
    void scissor(int x, int y, int w, int h) {
        canvas->clip = GetCollisionRec(canvas->bounds, {float(x), float(y), float(w), float(h)});
    }
    void endScissor() { canvas->clip = canvas->bounds; }
    void blend(int mode) { canvas->additive = mode == BLEND_ADDITIVE; }
    void endBlend() { canvas->additive = false; }
    void clear(Color c) { rectangle(canvas->bounds, c); }

    void rectangle(Rectangle r, Color col) {
        if (r.width <= 0 || r.height <= 0) return;
        quad({r.x, r.y}, {r.x + r.width, r.y}, {r.x + r.width, r.y + r.height}, {r.x, r.y + r.height},
             col, col, col, col);
    }
    void border(Rectangle r, float t, Color c) {
        rectangle({r.x, r.y, r.width, t}, c);
        rectangle({r.x, r.y + r.height - t, r.width, t}, c);
        rectangle({r.x, r.y + t, t, r.height - 2 * t}, c);
        rectangle({r.x + r.width - t, r.y + t, t, r.height - 2 * t}, c);
    }
    void rounded(Rectangle r, float roundness, int n, Color c) {
        if (r.width <= 0 || r.height <= 0) return;
        const float radius = std::min(r.width, r.height) * std::clamp(roundness, 0.0f, 1.0f) / 2;
        const std::array corners{Vector2{r.x + r.width - radius, r.y + r.height - radius},
            Vector2{r.x + radius, r.y + r.height - radius}, Vector2{r.x + radius, r.y + radius},
            Vector2{r.x + r.width - radius, r.y + radius}};
        const Vector2 center{r.x + r.width * 0.5f, r.y + r.height * 0.5f};
        auto previous = arc(corners.back(), radius, radius, 360);
        n = std::max(n, 1);
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j <= n; ++j) {
                const auto p = arc(corners[i], radius, radius, 90 * (i + float(j) / n));
                triangle(center, previous, p, c);
                previous = p;
            }
        }
    }
    void gradientV(int x, int y, int w, int h, Color a, Color b) {
        quad({float(x),float(y)}, {float(x+w),float(y)}, {float(x+w),float(y+h)}, {float(x),float(y+h)}, a,a,b,b);
    }
    void gradientH(int x, int y, int w, int h, Color a, Color b) {
        quad({float(x),float(y)}, {float(x+w),float(y)}, {float(x+w),float(y+h)}, {float(x),float(y+h)}, a,b,b,a);
    }
    void line(Vector2 a, Vector2 b, float t, Color c) {
        const float dx = b.x - a.x, dy = b.y - a.y, length = std::hypot(dx, dy);
        if (length <= 0) return;
        const float x = -dy * t / (2 * length), y = dx * t / (2 * length);
        quad({a.x+x,a.y+y}, {b.x+x,b.y+y}, {b.x-x,b.y-y}, {a.x-x,a.y-y}, c,c,c,c);
    }
    void lineV(Vector2 a, Vector2 b, Color c) { line(a, b, 1, c); }
    void lineXY(int x, int y, int x2, int y2, Color c) { lineV({float(x),float(y)}, {float(x2),float(y2)}, c); }
    void spline(const Vector2* p, int n, float t, Color c) {
        for (int i = 1; i < n; ++i) line(p[i-1], p[i], t, c);
    }
    void triangle(Vector2 a, Vector2 b, Vector2 c, Color col) { emit(vertex(a,col),vertex(b,col),vertex(c,col)); }
    void triangleLines(Vector2 a, Vector2 b, Vector2 c, Color col) {
        lineV(a,b,col); lineV(b,c,col); lineV(c,a,col);
    }
    void ring(Vector2 p, float r, float R, float a, float b, int n, Color c) {
        for (int i = 0; i < n; ++i) {
            const float u = std::lerp(a,b,float(i)/n), v = std::lerp(a,b,float(i+1)/n);
            const auto m = arc(p,R,R,u), q = arc(p,R,R,v);
            if (r <= 0) triangle(p,m,q,c);
            else quad(arc(p,r,r,u),m,q,arc(p,r,r,v),c,c,c,c);
        }
    }
    void sector(Vector2 p, float r, float a, float b, int n, Color c) { ring(p,0,r,a,b,n,c); }
    void circle(Vector2 p, float r, Color c) { sector(p,r,0,360,int(std::clamp(r, 12.0f, 64.0f)),c); }
    void circleLines(int x, int y, float r, Color c) { ring({float(x),float(y)},r-1,r,0,360,24,c); }
    void ellipse(int x, int y, float rx, float ry, Color c) {
        const Vector2 p{float(x),float(y)};
        for (int i = 0; i < 48; ++i) triangle(p,arc(p,rx,ry,i*7.5f),arc(p,rx,ry,(i+1)*7.5f),c);
    }
    void ellipseLines(int x, int y, float rx, float ry, Color c) {
        const Vector2 p{float(x),float(y)};
        for (int i = 0; i < 24; ++i) lineV(arc(p,rx,ry,i*15.0f),arc(p,rx,ry,(i+1)*15.0f),c);
    }
    void polygon(Vector2 p, int n, float r, float rotation, Color c) { sector(p,r,rotation,rotation+360,n,c); }
    float textWidth(const char* text, float size) {
        const auto count = std::ranges::count_if(std::string_view(text), [](unsigned char c) { return (c & 0xC0) != 0x80; });
        return float(count) * size * 0.6f;
    }
    void text(const char* s, Vector2 p, float size, Color color) {
        const float dot = size * 0.1f;
        for (; *s; ++s, p.x += 6 * dot) {
            if ((static_cast<unsigned char>(*s) & 0xC0) == 0x80) {
                p.x -= 6 * dot;
                continue;
            }
            const auto g = glyph(*s);
            for (int row = 0; row < 7; ++row) {
                for (int col = 0; col < 5;) {
                    const int first = col;
                    while (col < 5 && (g[row] & (16 >> col))) ++col;
                    if (first == col) ++col;
                    else rectangle({p.x + first * dot, p.y + (row + 1) * dot, (col - first) * dot, dot}, color);
                }
            }
        }
    }
}
