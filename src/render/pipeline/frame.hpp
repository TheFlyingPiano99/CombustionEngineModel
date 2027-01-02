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
    uint64_t extentGeneration=0;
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
    Matrix transform;
};
struct Instance { Vector4 positionAngle,sizeTint; };
struct SkinVertex { Vector3 position,normal; float u,v; };
// Vertex payloads are frame-owned, while static meshes are identified
// by slot and generation in the appropriate buffer table.
struct IndexRange { uint32_t first=0,count=0; };
struct Caster { Vector3 center; float radius; };
struct MaterialDraw {
    MeshId mesh;
    MaterialId material;
    IndexRange indices;
    Vector4 base,shade,emissive,outline;
};
struct ItemTransform {
    Vector4 modelX,modelY,modelZ,light;
    Vector4 placement,origin,toBlade,bladeSize;
};
struct ItemDraw {
    MeshId mesh;
    TextureId texture;
    IndexRange vertices;
    ItemTransform transform;
};
struct RouteDraw {
    enum class Kind {pavement,trim,prism};
    MeshId mesh;
    Kind kind;
    IndexRange vertices,instances;
    uint32_t binding=0;
};
struct InstanceDraw {
    enum class Kind {solid,plant,grass};
    MeshId mesh;
    Kind kind;
    IndexRange instances;
};
struct CameraPush {
    float16 viewProjection;
    Vector4 eye;
    Vector4 grassWind{}, grassVehicle{}, grassAxles{};
};
static_assert(sizeof(CameraPush)<=128);

// The avatar's material for character.vert/.frag and character_outline.vert/.frag.
struct CharacterPush {
    float16 viewProjection;
    Vector4 eye;
    Vector4 baseColor;
    Vector4 shade;
    Vector4 emissive;
};
static_assert(sizeof(CharacterPush) <= 128, "Vulkan guarantees 128 bytes of push constants");

// Views reference a contiguous sequence of draw ranges. Layer -1 is
// the shared workshop and directional atlas. Local layers follow in
// ascending order so each is cleared just once, including paired lanterns.
struct DepthDraw { IndexRange vertices; bool hall; };
struct GroundDraw {
    // All ranges index immutable frame-owned batches, including shadow views.
    IndexRange routes{},terrain{};
};
struct DepthView {
    CameraPush camera;
    Vector4 tile;
    int32_t layer,scenery; // -1 for no scenery, 0 for local, 1..3 for cascades
    IndexRange casters{},terrain{};
    GroundDraw ground{};
    bool character=false;
    bool reuse=false,denied=false;
};
struct DepthPlan {
    uint32_t width=0,height=0,layers=0;
    std::vector<DepthView> views;
    std::vector<DepthDraw> draws;
    void reset(uint32_t w,uint32_t h,uint32_t active) {
        width=w;
        height=h;
        layers=active;
        views.clear();
        draws.clear();
    }
    DepthView& begin(const CameraPush& camera,Vector4 tile,int32_t layer,int32_t scenery) {
        auto& view=views.emplace_back(DepthView{camera,tile,layer,scenery});
        view.casters.first=uint32_t(draws.size());
        return view;
    }
    bool valid(size_t capacity) const {
        if(!width || !height || layers>capacity) return false;
        int32_t prior=-1;
        size_t used=0;
        for(const auto& view:views) {
            if(view.layer<prior || view.layer>prior+1 || view.scenery< -1 || view.scenery>3) return false;
            const auto w=view.layer<0 ? width : Rig::side;
            const auto h=view.layer<0 ? height : Rig::side;
            const auto p=view.tile;
            if(!(p.x>=0 && p.y>=0 && p.z>0 && p.x+p.z<=w && p.y+p.z<=h)) return false;
            if((view.reuse || view.denied) && (view.scenery>0 || (view.reuse && view.denied))) return false;
            if(view.casters.first!=used || view.casters.count>draws.size()-used) return false;
            used+=view.casters.count;
            prior=view.layer;
        }
        return uint32_t(prior+1)==layers && used==draws.size();
    }
    void add(uint32_t first,uint32_t count,bool hall=false) {
        if(!count) return;
        draws.push_back({{first,count},hall});
        ++views.back().casters.count;
    }
};
// Reserve only dirty faces after validating history. A partially funded
// lantern must lose its entire assignment, including any previous hits.
inline bool fundDepth(std::span<DepthView> group,ShadowBudget& budget,ShadowStats& stats) {
    uint32_t updates=0;
    uint64_t pixels=0;
    for(const auto& view:group) if(!view.reuse) {
        ++updates;
        pixels+=uint64_t(view.tile.z)*uint64_t(view.tile.z);
    }
    if(stats.charge(budget,updates,pixels)) return true;
    for(auto& view:group) {
        view.reuse=false;
        view.denied=true;
    }
    return false;
}
struct VehicleDraw {
    IndexRange indices,instances;
    bool card;
};
struct CrownDraw {
    uint64_t blades,trees;
    uint32_t count,retained;
};
struct RailDraw { uint64_t offset; uint32_t count; };
struct WorldDraw {
    CameraPush camera{};
    GroundDraw ground{};
};
struct ScenePlan {
    WorldDraw nearView,farView;
    IndexRange opaque,afterTrain;
    uint32_t hallFirst=0,hallCount=0;
    std::array<RailDraw,2> trains{};
    bool water=false;
    IndexRange leaves{};
    uint32_t leafCount=0,crownIndices=0;
    static constexpr uint32_t crownGroup=256;
    std::array<std::vector<VehicleDraw>,6> vehicles;
    std::array<std::vector<CrownDraw>,6> crowns;
    std::vector<IndexRange> terrain;
};
struct FrameGeometry {
    ScenePlan scene;
    DepthPlan depth;
    std::vector<Instance> traffic;
    std::vector<Caster> vehicleBounds;
    std::vector<SkinVertex> skin;
    std::vector<MaterialDraw> character;
    std::vector<ItemDraw> inventory;
    std::vector<RouteDraw> routes;
    // Near, far, local shadow, then one list per directional cascade.
    std::array<std::vector<InstanceDraw>,6> scenery;
};

// Full projection for selection, reversed-Z ranges for drawing. Scene
// coordinates are in clusters.unit per metre except for the miniature globe.
struct DisplayCamera {
    forward_plus::View clusters;
    Matrix selection,nearProjection,farProjection,nearRelative,farRelative;
    float nearPlane,split,farPlane,splitMeters,boundary,cloudRadiusMeters;
    bool globe;
};
struct CloudField {
    Vector4 grid;
    std::array<float,64> cover;
};
struct Environment {
    Vector4 equatorX,equatorY,pole,moon,lunarNorth;
    Vector4 skyDirection,skyColor,ambient,source,clouds,wind;
    Vector3 itemDirection,itemColor;
    CloudField globalClouds,regionalClouds;
    Vector4 hallMin,hallMax,rooms,immersion,wakeBounds;
    std::array<Vector4,8> canalWaves;
    Vector2 wetness;
    float fadeStart,farMeters;
    Vector4 ranges,lod,aerial,flight,terrainRange;
    std::array<uint32_t,4> tileMask;
    std::array<float,1024> arrivals;
    std::array<Vector4,100> plants;
    std::array<Vector4,4> impacts;
    std::array<float,4> impactAge;
};
inline CameraPush worldCamera(const DisplayCamera& display,CameraPush view,bool far) {
    if(!display.globe) {
        view.eye.w=0;
        view.viewProjection=MatrixToFloatV(far ? display.farRelative : display.nearRelative);
    }
    return view;
}
// Sub-frame 0 is now and sub-frame k > 0 lies (k - 1 + phase) / (count - 1) of the span back (matches
// motion_blur.frag, which sums every sub-frame's weight from the spacing).
struct BlurPush {
    uint32_t count;
    float phase;
    float centreTop;
    float centreBottom;
    float halfWidth;
    float jitter;
    uint32_t seed;
    uint32_t hasGlass;
    uint32_t internalCount;
    float internalHalfWidth;
    uint32_t rotorInFront;
    // Camera basis used by motion_blur.frag to reconstruct the world ray
    // for the sky and aerial perspective over visible surfaces.
    float forwardX, forwardY, forwardZ;
    float rightX, rightY, rightZ;
    float upX, upY, upZ;
    float tanHalfFov;
    float aspect;
    float eyeX,eyeY,eyeZ,nearMeters;
};
static_assert(sizeof(BlurPush) <= 128, "Vulkan guarantees 128 bytes of push constants");

// One sub-frame of the moving parts for propeller_blur.vert/.frag: the camera, which moment, the shutter, and
// how many parts' transforms each moment holds.
struct PropellerPush {
    float16 viewProjection;
    Vector4 eye;
    uint32_t index;
    float centreTop;
    float centreBottom;
    float halfWidth;
    float jitter;
    uint32_t seed;
    uint32_t partCount;
    uint32_t hasGlass;
};
static_assert(sizeof(PropellerPush) <= 128, "Vulkan guarantees 128 bytes of push constants");

// Ranges address the animated vertex buffer for this frame. Indexed
// exhaust particles share it with the unindexed dust before and after.
struct ResolvePlan {
    CameraPush camera{};
    BlurPush blur{};
    IndexRange glass,internals,rotor,hub,particles,exhaust;
    uint32_t parts=0,indexCount=0;
    uint64_t indexOffset=0;
    bool inventory=false;
    bool moving() const { return blur.count || blur.internalCount; }
};
struct ShadowWork {
    uint32_t updated=0,reused=0;
    uint64_t texels=0,draws=0;
};

// One draw per submitted batch, including each canopy group. Directional
// cascades do not consume local-light update capacity.
inline ShadowWork localShadowWork(const FrameGeometry& g) {
    ShadowWork work;
    for(const auto& view:g.depth.views) {
        if(view.scenery>0 || view.denied) continue;
        if(view.reuse) { ++work.reused; continue; }
        ++work.updated;
        work.texels+=uint64_t(view.tile.z)*uint64_t(view.tile.z);
        work.draws+=view.casters.count;
        if(view.terrain.count) work.draws+=view.ground.terrain.count+view.ground.routes.count;
        if(view.character) work.draws+=g.character.size();
        if(view.scenery==0) {
            work.draws+=g.scene.vehicles[2].size()+g.scenery[2].size();
            for(const auto& crown:g.scene.crowns[2])
                work.draws+=(uint64_t(crown.count)+ScenePlan::crownGroup-1)/ScenePlan::crownGroup;
        }
    }
    return work;
}
struct RenderFrame {
    uint64_t id,device,origin;
    uint32_t width,height;
    double seconds;
    DisplayCamera camera;
    Environment environment;
    FrameGeometry geometry;
    ResolvePlan resolve;
    std::vector<Draw> draws;
    std::vector<Overlay> overlays;
    std::vector<Vector3> vertices;
    std::vector<Rig> rigs;
    std::vector<LocalLight> lights;
    uint64_t extentGeneration=0;
};
using Snapshot=std::shared_ptr<const RenderFrame>;
inline Snapshot submitFrame(RenderFrame frame) {
    return std::make_shared<const RenderFrame>(std::move(frame));
}
// Read exactly one bounded fixture record. A clean end of stream returns null.
Snapshot readFrame(std::istream&);
}
