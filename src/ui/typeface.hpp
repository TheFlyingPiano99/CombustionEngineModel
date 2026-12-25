#pragma once
#include <raylib.h>
#include <algorithm>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace workshop_ui {
// Only CPU glyph bitmaps are used. No OpenGL context or device access on the worker.
class Typeface {
    std::unordered_map<int,GlyphInfo> glyphs;
    GlyphInfo* data=nullptr;
    int count=0;
public:
    Typeface(const std::vector<unsigned char>& file,int size,int last=0x52f) {
        std::vector<int> codes;
        for (int c=32;c<=last;++c) codes.push_back(c);
        if(last>=0x52f) for (int c=0x1e00;c<=0x1eff;++c) codes.push_back(c);
        for (int c:{0x2013,0x2014,0x2018,0x2019,0x201c,0x201d}) codes.push_back(c);
        count=int(codes.size());
        if (!file.empty()) data=LoadFontData(file.data(),int(file.size()),size,codes.data(),count,FONT_DEFAULT);
        if (data) for (int i=0;i<count;++i)
            if (data[i].advanceX>0 || data[i].image.data) glyphs.emplace(codes[i],data[i]);
    }
    ~Typeface(){if (data) UnloadFontData(data,count);}
    Typeface(const Typeface&)=delete;
    Typeface& operator=(const Typeface&)=delete;
    int layout(std::string_view name,auto visit) const {
        int x=0;
        for (auto p=name.data();p!=name.data()+name.size();) {
            int length=0;
            const int c=GetCodepointNext(p,&length);
            p+=std::clamp(length,1,int(name.data()+name.size()-p));
            auto it=glyphs.find(c);
            if (it==glyphs.end()) it=glyphs.find('?');
            if (it==glyphs.end()) continue;
            const auto& g=it->second;
            if (g.image.data) visit(x+g.offsetX,g.offsetY,g.image);
            x+=g.advanceX;
        }
        return x;
    }
};
} // namespace workshop_ui
