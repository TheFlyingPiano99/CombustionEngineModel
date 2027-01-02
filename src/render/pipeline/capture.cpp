#include "capture.hpp"
#include <bit>
#include <cstring>
#include <algorithm>
#include <stdexcept>
#include <type_traits>

namespace SimulatorSandbox::render {
namespace {
static_assert(std::endian::native==std::endian::little && sizeof(float)==4);
constexpr uint32_t magic=0x49555450; // PTUI
constexpr uint32_t version=1;
constexpr uint32_t maxVertices=4*1024*1024;

size_t imageBytes(uint32_t w,uint32_t h) {
    if(!w || !h || w>8192 || h>8192 || uint64_t(w)*h>16*1024*1024)
        throw std::invalid_argument("Invalid interface capture texture extent");
    return size_t(w)*h*4;
}

void checkHeader(const PanelCapture& c,uint32_t size) {
    if(!size || size>maxVertices || !c.vertices.count || c.vertices.count%3 ||
       c.vertices.first>size || c.vertices.count>size-c.vertices.first)
        throw std::invalid_argument("Invalid interface mesh range");
    const auto match=[&](auto source,auto wanted,const char* message) {
        if(source!=wanted || !source.id.generation || !source.version.revision ||
           source.version.device!=c.device || source.version.origin!=c.origin)
            throw std::invalid_argument(message);
    };
    match(c.mesh,c.drawMesh,"Missing or stale interface mesh");
    match(c.material,c.drawMaterial,"Missing or stale interface material");
    match(c.plate,c.surface.plate,"Missing or stale interface texture");
    match(c.background,c.load,"Missing or stale input attachment");
    if(c.plate.id.slot==c.background.id.slot)
        throw std::invalid_argument("Aliased interface texture slots");
    if(c.surface.blend!=PanelMaterial::Blend::premultiplied ||
       c.surface.sampler!=PanelMaterial::Sampler::linearRepeat)
        throw std::invalid_argument("Unsupported interface material");
    for(auto x:MatrixToFloatV(c.projection).v)
        if(!std::isfinite(x)) throw std::invalid_argument("Invalid interface projection");
}

// Encode scalar fields individually so struct padding never enters the file.
template<class Capture,class Field>
void header(Capture& c,Field field) {
    field(c.frame); field(c.device); field(c.origin);
    field(c.width); field(c.height); field(c.plateWidth); field(c.plateHeight);
    const auto key=[&](auto& r) {
        field(r.id.slot); field(r.id.generation);
        field(r.version.device); field(r.version.origin); field(r.version.revision);
    };
    key(c.mesh); key(c.plate); key(c.background); key(c.material);
    key(c.surface.plate); field(c.surface.blend); field(c.surface.sampler);
    key(c.drawMesh); key(c.drawMaterial); key(c.load);
    field(c.vertices.first); field(c.vertices.count);
    static_assert(sizeof(Matrix)==64);
    field(c.projection);
}
}

void PanelCapture::validate(bool generatedBackground) const {
    if(geometry.size()>maxVertices) throw std::invalid_argument("Oversized interface mesh");
    checkHeader(*this,uint32_t(geometry.size()));
    const auto bytes=imageBytes(width,height);
    if(pixels.size()!=imageBytes(plateWidth,plateHeight) || base.size()!=(generatedBackground ? 0 : bytes))
        throw std::invalid_argument("Invalid interface texture payload");
    for(const auto& v:geometry)
        if(!std::isfinite(v.position.x) || !std::isfinite(v.position.y) || !std::isfinite(v.position.z))
            throw std::invalid_argument("Invalid interface vertex");
}

namespace {
constexpr uint32_t globeMagic=0x4c475450; // PTGL
void writeOverlay(std::ostream& out,const PanelCapture& c,uint32_t tag) {
    const auto field=[&](const auto& value) {
        out.write(reinterpret_cast<const char*>(&value),sizeof(value));
    };
    field(tag); field(version);
    header(c,field);
    field(uint32_t(c.geometry.size()));
    const auto write=[&](const auto& data) {
        out.write(reinterpret_cast<const char*>(data.data()),std::streamsize(data.size()*sizeof(data[0])));
    };
    write(c.geometry); write(c.pixels);
    if(!c.base.empty()) write(c.base);
    if(!out) throw std::runtime_error("Cannot write interface capture");
}

PanelCapture readOverlay(std::istream& in,uint32_t expected) {
    const auto field=[&](auto& value) {
        if(!in.read(reinterpret_cast<char*>(&value),sizeof(value)))
            throw std::invalid_argument("Truncated interface capture header");
    };
    uint32_t tag,format,size;
    field(tag); field(format);
    if(tag!=expected || format!=version) throw std::invalid_argument("Unknown interface capture format");
    PanelCapture c;
    header(c,field);
    field(size);
    checkHeader(c,size);
    const auto plate=imageBytes(c.plateWidth,c.plateHeight),base=imageBytes(c.width,c.height);
    const auto read=[&](auto& data,size_t count) {
        data.resize(count);
        if(!in.read(reinterpret_cast<char*>(data.data()),std::streamsize(count*sizeof(data[0]))))
            throw std::invalid_argument("Truncated interface capture payload");
    };
    read(c.geometry,size); read(c.pixels,plate);
    if(tag==magic) read(c.base,base);
    c.validate(tag==globeMagic);
    return c;
}

size_t skyBytes(const SkyImage& s) {
    if(!s.width || !s.height || s.width>8192 || s.height>4096 ||
       (s.levels!=1 && s.levels!=std::bit_width(std::max(s.width,s.height))))
        throw std::invalid_argument("Invalid sky texture extent or mip count");
    return size_t(s.width)*s.height*4;
}

// All three resources are a single immutable snapshot of the resolve pass.
void checkGlobe(const GlobeCapture& c) {
    if(c.inputs!=Version{c.panel.device,c.panel.origin,c.panel.frame} ||
       !c.inputs.revision || c.inputs!=c.panel.background.version)
        throw std::invalid_argument("Stale globe resources");
    const auto& b=c.blur;
    if(b.count || b.internalCount || b.hasGlass || !(b.tanHalfFov>0 && b.aspect>0))
        throw std::invalid_argument("Unsupported globe resolve");
    static_assert(sizeof(BlurPush)==104);
    const auto values=std::bit_cast<std::array<float,26>>(b);
    for(size_t i=11;i<values.size();++i)
        if(!std::isfinite(values[i])) throw std::invalid_argument("Invalid globe camera");
    const auto uniform=[&](size_t offset) {
        float value;
        std::memcpy(&value,c.lighting.data()+offset,sizeof(value));
        return value;
    };
    const forward_plus::Grid grid(c.panel.width,c.panel.height,0);
    if(std::memcmp(&grid,c.lighting.data(),sizeof(grid)) || uniform(c.skyOffset+12)!=0 ||
       uniform(c.flightOffset)!=0)
        throw std::invalid_argument("Invalid globe lighting or clipmap offset");
}
template<class Capture,class Field>
void inputs(Capture& c,Field field) {
    field(c.inputs.device); field(c.inputs.origin); field(c.inputs.revision);
    field(c.vendorId); field(c.deviceId);
    field(c.blur); field(c.lighting);
    for(auto* s:{&c.stars,&c.moon}) {
        field(s->width); field(s->height); field(s->levels);
        skyBytes(*s);
    }
}
}

void writePanel(std::ostream& out,const PanelCapture& c) {
    c.validate();
    writeOverlay(out,c,magic);
}
PanelCapture readPanel(std::istream& in) {
    auto c=readOverlay(in,magic);
    if(in.peek()!=std::char_traits<char>::eof()) throw std::invalid_argument("Trailing interface capture data");
    return c;
}

void SkyImage::assign(uint32_t w,uint32_t h,uint32_t mipCount,const void* source) {
    width=w; height=h; levels=mipCount;
    const auto* bytes=static_cast<const uint8_t*>(source);
    pixels.assign(bytes,bytes+skyBytes(*this));
}

void GlobeCapture::validate() const {
    panel.validate(true);
    checkGlobe(*this);
    if(atlas.size()!=atlasWords || stars.pixels.size()!=skyBytes(stars) || moon.pixels.size()!=skyBytes(moon))
        throw std::invalid_argument("Invalid globe texture payload");
}

void writeGlobe(std::ostream& out,const GlobeCapture& c) {
    c.validate();
    writeOverlay(out,c.panel,globeMagic);
    inputs(c,[&](const auto& value){out.write(reinterpret_cast<const char*>(&value),sizeof(value));});
    out.write(reinterpret_cast<const char*>(c.atlas.data()),c.atlas.size()*4);
    for(const auto* s:{&c.stars,&c.moon})
        out.write(reinterpret_cast<const char*>(s->pixels.data()),s->pixels.size());
    if(!out) throw std::runtime_error("Cannot write globe capture");
}

GlobeCapture readGlobe(std::istream& in) {
    GlobeCapture c;
    c.panel=readOverlay(in,globeMagic);
    const auto read=[&](void* data,size_t bytes) {
        if(!in.read(static_cast<char*>(data),bytes)) throw std::invalid_argument("Truncated globe capture");
    };
    inputs(c,[&](auto& value){read(&value,sizeof(value));});
    checkGlobe(c);
    c.atlas.resize(c.atlasWords);
    read(c.atlas.data(),c.atlas.size()*4);
    for(auto* s:{&c.stars,&c.moon}) {
        s->pixels.resize(skyBytes(*s));
        read(s->pixels.data(),s->pixels.size());
    }
    if(in.peek()!=std::char_traits<char>::eof()) throw std::invalid_argument("Trailing globe capture data");
    return c;
}
}
