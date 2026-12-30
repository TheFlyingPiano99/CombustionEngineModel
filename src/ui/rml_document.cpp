#include "ui/rml_document.hpp"
#include "ui/stencil.hpp"
#ifdef ENGINE_VULKAN_VIEW
#include "ui/workshop_ui.hpp"
#endif
#include <RmlUi/Core.h>
#include <RmlUi/Core/ComputedValues.h>
#include <RmlUi/Core/MeshUtilities.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <stdexcept>

namespace ui {
namespace {
using namespace Rml;

// Match the existing canvas lettering on both targets without needing a GPU font atlas.
class Stencil : public FontEngineInterface {
    std::map<int, FontMetrics> metrics;
public:
    FontFaceHandle GetFontFaceHandle(const String&, Style::FontStyle, Style::FontWeight, int size) override {
        return std::max(1, size);
    }
    const FontMetrics& GetFontMetrics(FontFaceHandle h) override {
        const float s = float(h);
        return metrics.try_emplace(int(h), FontMetrics{int(h), .8f*s, .2f*s, s, .5f*s, .1f*s, 1}).first->second;
    }
    int GetStringWidth(FontFaceHandle h, StringView value, const TextShapingContext&, Character) override {
        int count = 0;
        for (unsigned char c : value) if ((c & 0xc0) != 0x80) ++count;
        return int(std::round(count * float(h) * .6f));
    }
    int GenerateString(RenderManager&, FontFaceHandle h, FontEffectsHandle, StringView value,
                       Vector2f p, ColourbPremultiplied color, float, const TextShapingContext& shaping,
                       TexturedMeshList& meshes) override {
        meshes.clear();
        auto& mesh = meshes.emplace_back().mesh;
        const float dot = float(h) * .1f;
        for (unsigned char c : value) {
            if ((c & 0xc0) == 0x80) continue;
            const auto glyph = workshop_ui::glyph(char(c));
            for (int y = 0; y < 7; ++y) {
                for (int x = 0; x < 5;) {
                    int first = x;
                    while (x < 5 && (glyph[y] & (16 >> x))) ++x;
                    if (x == first) ++x;
                    else MeshUtilities::GenerateQuad(mesh, {p.x + first*dot, p.y + (y-7)*dot},
                                                     {(x-first)*dot, dot}, color);
                }
            }
            p.x += 6*dot;
        }
        return GetStringWidth(h, value, shaping, Character::Null);
    }
};

class Renderer : public RenderInterface {
    Rectanglei clip{};
    bool clipping = false;
public:
    CompiledGeometryHandle CompileGeometry(Span<const Vertex> vertices, Span<const int> indices) override {
        return reinterpret_cast<CompiledGeometryHandle>(new Rml::Mesh{{vertices.begin(), vertices.end()},
                                                                  {indices.begin(), indices.end()}});
    }
    void ReleaseGeometry(CompiledGeometryHandle handle) override { delete reinterpret_cast<Rml::Mesh*>(handle); }
    void RenderGeometry(CompiledGeometryHandle handle, Vector2f offset, TextureHandle) override {
        const auto& mesh = *reinterpret_cast<Rml::Mesh*>(handle);
        auto point = [&](int i) {
            auto p = mesh.vertices[mesh.indices[i]].position + offset;
            return ::Vector2{p.x, p.y};
        };
        for (int i = 0; i + 2 < int(mesh.indices.size()); i += 3) {
            const auto c = mesh.vertices[mesh.indices[i]].colour;
            if (!c.alpha) continue;
            auto straight = [&](int channel) { return static_cast<unsigned char>(std::min(255, channel*255/c.alpha)); };
            Color color{straight(c.red), straight(c.green), straight(c.blue), c.alpha};
#ifdef ENGINE_VULKAN_VIEW
            workshop_ui::triangle(point(i), point(i+1), point(i+2), color);
#else
            DrawTriangle(point(i), point(i+1), point(i+2), color);
#endif
        }
    }
    TextureHandle LoadTexture(Vector2i&, const String&) override { return 0; }
    TextureHandle GenerateTexture(Span<const byte>, Vector2i) override { return 0; }
    void ReleaseTexture(TextureHandle) override {}
    void EnableScissorRegion(bool enable) override {
        if (clipping) {
#ifdef ENGINE_VULKAN_VIEW
            workshop_ui::endScissor();
#else
            EndScissorMode();
#endif
        }
        clipping = enable;
        if (enable) {
#ifdef ENGINE_VULKAN_VIEW
            workshop_ui::scissor(clip.Left(), clip.Top(), clip.Width(), clip.Height());
#else
            BeginScissorMode(clip.Left(), clip.Top(), clip.Width(), clip.Height());
#endif
        }
    }
    void SetScissorRegion(Rectanglei region) override {
        clip = region;
        if (clipping) EnableScissorRegion(true);
    }
};

// Render() runs synchronously. A scoped binding lets a panel draw another
// document without retaining any references to the caller's simulation data.
struct PaintScope {
    static inline thread_local const Painter* current = nullptr;
    const Painter* previous = current;
    explicit PaintScope(const Painter& painter) { current = &painter; }
    ~PaintScope() { current = previous; }
};

class InstrumentElement final : public Element {
public:
    using Element::Element;
    void OnRender() override {
        const auto* painter = PaintScope::current;
        if (!painter || !*painter) return;
        const auto& style = GetComputedValues();
        const auto ink = style.color();
        const auto align = style.text_align();
        (*painter)({GetId(), GetAttribute<String>("kind", ""), GetAttribute<String>("label", ""),
                    {GetAbsoluteLeft(), GetAbsoluteTop(), GetOffsetWidth(), GetOffsetHeight()},
                    {ink.red, ink.green, ink.blue, ink.alpha}, style.font_size(),
                    align == Style::TextAlign::Center ? .5f : align == Style::TextAlign::Right ? 1.f : 0.f});
    }
};

struct Runtime {
    ElementInstancerGeneric<InstrumentElement> instruments;
    Renderer renderer;
    Stencil font;
    int serial = 0;
    Runtime() {
        SetRenderInterface(&renderer);
        SetFontEngineInterface(&font);
        if (!Initialise()) throw std::runtime_error("Cannot initialise RmlUi");
        Factory::RegisterElementInstancer("instrument", &instruments);
    }
    ~Runtime() { Shutdown(); }
};
}

struct Document::Impl {
    Rml::Context* context;
    Rml::ElementDocument* document;
    // Structural elements live for the lifetime of the document. Repeated rows
    // are hidden and reused, and only leaf text nodes are replaced.
    std::map<std::string, Rml::Element*> elements;
    std::map<std::string, std::string> values;
    std::map<std::string, size_t> counts;
    Impl(const char* asset) {
        // Source assets allow editing the checkout without a build. A distributed
        // executable uses the adjacent ui directory when the checkout is absent.
        namespace fs = std::filesystem;
        const auto* overrideDir = std::getenv("ENGINE_UI_DIR");
        fs::path directory = ENGINE_UI_DIR;
        if (overrideDir && *overrideDir) directory = overrideDir;
        else if (!fs::exists(directory)) directory = fs::path(GetApplicationDirectory()) / "ui";
        const auto path = (directory / asset).generic_string();
        static Runtime runtime;
        context = Rml::CreateContext("surface-" + std::to_string(++runtime.serial), {1,1});
        if (!context) throw std::runtime_error("Cannot create UI context");
        document = context->LoadDocument(path);
        if (!document) {
            Rml::RemoveContext(context->GetName());
            throw std::runtime_error("Cannot load UI asset " + path);
        }
        document->Show();
    }
    ~Impl() { Rml::RemoveContext(context->GetName()); }
    Rml::Element& get(const std::string& id) {
        auto& e = elements[id];
        if (!e) e = document->GetElementById(id);
        if (!e) throw std::runtime_error("Missing UI element " + id);
        return *e;
    }
};

Document::Document(const char* asset) : impl(std::make_unique<Impl>(asset)) {}
Document::~Document() = default;
void Document::show(const std::string& id, bool visible) { style(id, "hidden", !visible); }
void Document::style(const std::string& id, const char* name, bool enabled) {
    impl->get(id).SetClass(name, enabled);
}
void Document::text(const std::string& id, const std::string& value) {
    auto [it, added] = impl->values.try_emplace(id, value);
    if (!added && it->second == value) return;
    it->second = value;
    impl->get(id).SetInnerRML(Rml::StringUtilities::EncodeRml(value));
}
void Document::percent(const std::string& id, float fraction) {
    impl->get(id).SetProperty("width", std::to_string(std::clamp(fraction, 0.f, 1.f)*100) + "%");
}
void Document::move(const std::string& id, ::Vector2 p) {
    auto& e = impl->get(id);
    e.SetProperty("left", std::to_string(p.x)+"px");
    e.SetProperty("top", std::to_string(p.y)+"px");
}
void Document::background(const std::string& id, Color color) {
    impl->get(id).SetProperty("background-color", "rgb(" + std::to_string(color.r) + "," +
        std::to_string(color.g) + "," + std::to_string(color.b) + ")");
}
void Document::repeat(const std::string& id, size_t count) {
    auto& rows = impl->get(id+"-list");
    auto& allocated = impl->counts[id];
    while (allocated < count) {
        auto row = impl->get(id+"-prototype").Clone();
        auto suffix = std::to_string(allocated++);
        row->SetId(id+suffix);
        Rml::ElementList fields;
        row->QuerySelectorAll(fields, "[field]");
        for (auto* field : fields) field->SetId(field->GetAttribute<Rml::String>("field", "")+suffix);
        // Instance actions are independent of the element ids used for styling.
        if (row->HasAttribute("action")) row->SetAttribute("action", row->GetAttribute<Rml::String>("action", "") + suffix);
        Rml::ElementList actions;
        row->QuerySelectorAll(actions, "[action]");
        for (auto* e : actions) e->SetAttribute("action", e->GetAttribute<Rml::String>("action", "") + suffix);
        rows.AppendChild(std::move(row));
    }
    for (size_t i = 0; i < allocated; ++i) show(id+std::to_string(i), i < count);
}
void Document::update(float w, float h, ::Vector2 mouse) {
    impl->context->SetDimensions({int(std::round(w)), int(std::round(h))});
    impl->context->Update();
    impl->context->ProcessMouseMove(int(mouse.x), int(mouse.y), 0);
    impl->context->Update();
}
std::string Document::action() const {
    for (auto* e = impl->context->GetHoverElement(); e; e = e->GetParentNode())
        if (e->HasAttribute("action")) return e->GetAttribute<Rml::String>("action", "");
    return {};
}
::Rectangle Document::box(const std::string& id) const {
    auto& e = impl->get(id);
    return {e.GetAbsoluteLeft(), e.GetAbsoluteTop(), e.GetOffsetWidth(), e.GetOffsetHeight()};
}
bool Document::scroll(const std::string& id, float& offset) {
    auto& e = impl->get(id);
    e.SetScrollTop(offset);
    offset = e.GetScrollTop();
    return e.GetScrollHeight() > e.GetClientHeight();
}
void Document::render(const Painter& paint) {
    PaintScope scope(paint);
    impl->context->Render();
}
}
