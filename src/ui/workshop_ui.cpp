#include "ui/stencil.hpp"
#include "ui/workshop_ui.hpp"
#include <algorithm>
#include <cmath>
#include <string_view>

namespace SimulatorSandbox::workshop_ui {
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
    void exitKey(int key) { input->escapeReserved = key == GLFW_KEY_UNKNOWN; }
    void cursor(int shape) { input->cursor = shape; }
    void scissor(int x, int y, int w, int h) {
        canvas->clip = GetCollisionRec(canvas->bounds, {float(x), float(y), float(w), float(h)});
    }
    void endScissor() { canvas->clip = canvas->bounds; }
    void blend(int mode) { canvas->additive = mode != 0; }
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
            char letter=*s;
            // Keep the five-column stencil and one advance per UTF-8 letter.
            // A small overline leaves room for accents on printed street names.
            if(static_cast<unsigned char>(*s)==0xc3 && (s[1]&0xc0)==0x80) {
                unsigned i=s[1]&63;
                letter="AAAAAAACEEEEIIIIDNOOOOOxOUUUUYPSaaaaaaaceeeeiiiidnooooo/ouuuuypy"[i];
                auto mark=[&](int x,int y){rectangle({p.x+x*dot,p.y+y*dot,dot,dot},color);};
                switch(i%32) {
                    case 0:case 8:case 12:case 18:case 25: mark(1,-1);mark(2,0);break;
                    case 1:case 9:case 13:case 19:case 26:case 29: mark(3,-1);mark(2,0);break;
                    case 2:case 10:case 14:case 20:case 27: mark(2,-1);mark(1,0);mark(3,0);break;
                    case 4:case 11:case 15:case 22:case 28: mark(1,-1);mark(3,-1);break;
                    case 7: mark(2,8);mark(1,9);break;
                }
            } else if(static_cast<unsigned char>(*s)==0xc5 && (s[1]&0xc0)==0x80) {
                unsigned i=s[1]&63;
                if(i==16 || i==17 || i==48 || i==49) {
                    letter=i<48?(i==16?'O':'o'):(i==48?'U':'u');
                    for(int x:{1,3}) line({p.x+x*dot,p.y},{p.x+(x+1)*dot,p.y-dot},dot,color);
                }
            }
            const auto g = glyph(letter);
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
