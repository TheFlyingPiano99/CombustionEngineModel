#include "ui/typeface.hpp"
#define STB_TRUETYPE_IMPLEMENTATION
#include <stb_truetype.h>

namespace SimulatorSandbox {

namespace workshop_ui {
Typeface::Typeface(const std::vector<unsigned char>& file, int size, int last) {
    stbtt_fontinfo font{};
    if (file.empty() || !stbtt_InitFont(&font, file.data(), 0)) return;
    const float scale = stbtt_ScaleForPixelHeight(&font, float(size));
    int ascent;
    stbtt_GetFontVMetrics(&font, &ascent, nullptr, nullptr);
    auto add = [&](int code) {
        const int index = stbtt_FindGlyphIndex(&font, code);
        if (!index) return;
        auto& glyph = glyphs[code];
        int advance, right, bottom;
        stbtt_GetGlyphHMetrics(&font, index, &advance, nullptr);
        stbtt_GetGlyphBitmapBox(&font, index, scale, scale, &glyph.left, &glyph.top, &right, &bottom);
        glyph.advance = int(advance * scale);
        glyph.width = right - glyph.left;
        glyph.height = bottom - glyph.top;
        glyph.top += int(ascent * scale);
        glyph.mask.resize(glyph.width * glyph.height);
        if (!glyph.mask.empty())
            stbtt_MakeGlyphBitmap(&font, glyph.mask.data(), glyph.width, glyph.height,
                                  glyph.width, scale, scale, index);
    };
    for (int c = 32; c <= last; ++c) add(c);
    if (last >= 0x52f) for (int c = 0x1e00; c <= 0x1eff; ++c) add(c);
    for (int c : {0x2013,0x2014,0x2018,0x2019,0x201c,0x201d}) add(c);
}
}

} // namespace SimulatorSandbox
