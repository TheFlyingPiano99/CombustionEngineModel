#pragma once
#include <RmlUi/Core/StringUtilities.h>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace SimulatorSandbox {

namespace workshop_ui {
struct Glyph {
    int width{}, height{}, left{}, top{}, advance{};
    std::vector<unsigned char> mask;
};

class Typeface {
    std::unordered_map<int,Glyph> glyphs;
public:
    Typeface(const std::vector<unsigned char>& file, int size, int last = 0x52f);
    int layout(std::string_view name, auto visit) const {
        int x = 0;
        const auto end = name.data() + name.size();
        for (auto p = name.data(); p != end; p = Rml::StringUtilities::SeekForwardUTF8(p+1, end)) {
            auto it = glyphs.find(int(Rml::StringUtilities::ToCharacter(p, end)));
            if (it == glyphs.end()) it = glyphs.find('?');
            if (it == glyphs.end()) continue;
            const auto& g = it->second;
            if (!g.mask.empty()) visit(x + g.left, g.top, g);
            x += g.advance;
        }
        return x;
    }
};
}

} // namespace SimulatorSandbox
