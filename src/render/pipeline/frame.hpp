#pragma once
#include "shadows.hpp"
#include <istream>
#include <memory>

namespace SimulatorSandbox::render {
template<class Tag>
struct Id {
    uint32_t slot=0,generation=0;
    bool operator==(const Id&) const=default;
};
using MeshId=Id<struct Mesh>;
using TextureId=Id<struct Texture>;
using MaterialId=Id<struct Material>;
struct Version {
    uint64_t device=0,origin=0,revision=0;
    bool operator==(const Version&) const=default;
};
template<class Handle> struct Resource {
    Handle id;
    Version version;
    bool operator==(const Resource&) const=default;
};
struct DeviceEvent {
    enum class State {ready,deferred,failed,retired,lost,resized};
    State state;
    uint64_t device,frame;
    uint32_t width,height;
};
struct Draw {
    Resource<MeshId> mesh;
    Resource<MaterialId> material;
    Matrix transform;
    Vector4 bounds;
    uint32_t first,count;
};
struct Overlay {
    Resource<TextureId> texture;
    Vector4 clip;
    uint32_t first,count;
};
struct RenderFrame {
    uint64_t id,device,origin;
    uint32_t width,height;
    double seconds;
    forward_plus::View camera;
    Matrix nearProjection,farProjection;
    Vector4 sun,ambient,wind;
    std::vector<Draw> draws;
    std::vector<Overlay> overlays;
    std::vector<Vector3> vertices;
    std::vector<Rig> rigs;
    std::vector<forward_plus::Light> lights;
};
using Snapshot=std::shared_ptr<const RenderFrame>;
inline Snapshot submitFrame(RenderFrame frame) {
    return std::make_shared<const RenderFrame>(std::move(frame));
}
// Read exactly one bounded fixture record. A clean end of stream returns null.
Snapshot readFrame(std::istream&);
}
