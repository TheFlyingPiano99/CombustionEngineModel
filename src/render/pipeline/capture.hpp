#pragma once
#include "frame.hpp"
#include <ostream>

namespace SimulatorSandbox::render {
struct PanelVertex {
    Vector3 position;
    std::array<uint8_t,4> paint;
};
static_assert(sizeof(PanelVertex)==16 && offsetof(PanelVertex,paint)==12);

struct PanelMaterial {
    enum class Blend : uint32_t { premultiplied=1 };
    enum class Sampler : uint32_t { linearRepeat=1 };
    Resource<TextureId> plate;
    Blend blend=Blend::premultiplied;
    Sampler sampler=Sampler::linearRepeat;
};

// The input attachment is BGRA8 sRGB. The sampled plate is RGBA8 sRGB.
// The final output is deliberately absent from the capture.
struct PanelCapture {
    uint64_t frame=0,device=0,origin=0;
    uint32_t width=0,height=0,plateWidth=0,plateHeight=0;
    Resource<MeshId> mesh;
    Resource<TextureId> plate,background;
    Resource<MaterialId> material;
    PanelMaterial surface;
    Resource<MeshId> drawMesh;
    Resource<MaterialId> drawMaterial;
    Resource<TextureId> load;
    Matrix projection{};
    IndexRange vertices{};
    std::vector<PanelVertex> geometry;
    std::vector<uint8_t> pixels,base;

    void validate(bool generatedBackground=false) const;
};
void writePanel(std::ostream&,const PanelCapture&);
PanelCapture readPanel(std::istream&);

// PTGL v1 records the std140 bytes consumed by lighting.glsl and the
// complete aerial clipmap. Its first word is relocated to SSBO offset 0.
struct SkyImage {
    uint32_t width=0,height=0,levels=0;
    std::vector<uint8_t> pixels;
    void assign(uint32_t w,uint32_t h,uint32_t mipCount,const void* source);
};
struct GlobeCapture {
    static constexpr size_t skyOffset=208,plantsOffset=896,flightOffset=6704;
    static constexpr size_t atlasWords=144*(1+128*128);
    PanelCapture panel;
    Version inputs{};
    uint32_t vendorId=0,deviceId=0;
    BlurPush blur{};
    std::array<uint8_t,11408> lighting{};
    std::vector<uint32_t> atlas;
    SkyImage stars,moon;

    void validate() const;
};
void writeGlobe(std::ostream&,const GlobeCapture&);
GlobeCapture readGlobe(std::istream&);
}
