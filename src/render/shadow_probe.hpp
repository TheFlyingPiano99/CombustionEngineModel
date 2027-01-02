#pragma once
#include "pipeline/shadow_history.hpp"
#include "scene_vertex.hpp"
#include <bit>
#include <cstring>
#include <stdexcept>

namespace SimulatorSandbox::render {

// Diagnostic adapter for the forced-redraw path. Dynamic vertex streams
// have no producer revision yet. Compare the actual submitted payload once
// per distinct range and retain only the ranges used by the current frame.
class ShadowProbe {
    struct Stream {
        std::vector<std::byte> bytes;
        uint64_t revision=0,seen=0;
    };
    ShadowHistory history;
    std::map<std::pair<uint32_t,uint32_t>,Stream> streams;
    std::vector<SpatialCaster> traffic;
    uint64_t serial=0,revision=0;

    uint64_t observe(uint32_t first,uint32_t count,std::span<const std::byte> data) {
        auto& current=streams[{first,count}];
        if(current.seen!=serial) {
            current.seen=serial;
            if(!current.revision || current.bytes.size()!=data.size() ||
               (!data.empty() && std::memcmp(data.data(),current.bytes.data(),data.size()))) {
                current.bytes.assign(data.begin(),data.end());
                current.revision=++revision;
            }
        }
        return current.revision;
    }

public:
    uint64_t storage=0,scenery=0,alpha=0;
    struct Counts { uint32_t local=0,unchanged=0; };
    struct Trial { ShadowSlot slot; size_t offset; bool unchanged; };
    std::vector<Trial> trials,previous;
    std::vector<uint32_t> baseline;
    size_t texels=0;
    void discard(size_t first,size_t count) {
        for(auto& trial:std::span(trials).subspan(first,count)) {
            trial.unchanged=false;
            history.discard(trial.slot);
        }
    }

    // Called after the frame fence in timing runs, which never copy depth.
    void completeTimed() {
        trials.clear();
        texels=0;
        history.complete();
    }

    void complete(std::span<const uint32_t> depth) {
        if(depth.size()!=texels) throw std::logic_error("Missing shadow readback");
        for(const auto& current:trials) {
            if(!current.unchanged) continue;
            const auto prior=std::find_if(previous.begin(),previous.end(),[&](const Trial& old) {
                return old.slot==current.slot;
            });
            const auto count=size_t(current.slot.side)*current.slot.side;
            if(prior==previous.end() || std::memcmp(depth.data()+current.offset,baseline.data()+prior->offset,count*4))
                throw std::runtime_error("Shadow history marked a changed depth tile reusable");
        }
        baseline.assign(depth.begin(),depth.end());
        previous.swap(trials);
        completeTimed();
    }

    Counts track(const RenderFrame& frame,std::span<const SceneVertex> vertices,std::span<const Rig> fleet,
                 Vector4 lamp,float unit,uint64_t terrain,uint64_t hall) {
        ++serial;
        Counts counts;
        const auto& g=frame.geometry;
        traffic.clear();
        for(const auto& draw:g.scene.vehicles[2]) {
            const uint64_t model=uint64_t(draw.indices.first)<<32 | draw.indices.count;
            for(const auto& item:std::span(g.traffic).subspan(draw.instances.first,draw.instances.count)) {
                const auto p=item.positionAngle;
                traffic.push_back({{p.x,p.y,p.z},3.2f*unit,model,std::bit_cast<std::array<float,8>>(item)});
            }
        }
        history.begin(frame.device,frame.origin,16*unit,traffic);
        // The foliage vertex shader uses the elevation blend, retained
        // coverage and transient impacts even when the wind is stationary.
        // Observe once per frame, outside the per-light loop.
        const auto& env=frame.environment;
        std::array<float,122> deformation{};
        size_t n=0;
        deformation[n++]=env.skyColor.w;
        deformation[n++]=env.pole.w;
        for(const auto& plant:env.plants) deformation[n++]=plant.w;
        for(const auto& impact:env.impacts)
            for(float value:std::bit_cast<std::array<float,4>>(impact)) deformation[n++]=value;
        for(float age:env.impactAge) deformation[n++]=age;
        const auto foliage=observe(UINT32_MAX,1,std::as_bytes(std::span(deformation)));
        size_t rig=0;
        uint32_t beam=0;
        for(const auto& view:g.depth.views) {
            if(view.scenery>0) continue; // directional cascades always refresh
            const bool local=view.layer>=0;
            ShadowFace key;
            key.slot={local ? storage : 1,view.layer,uint32_t(view.tile.x),uint32_t(view.tile.y),uint32_t(view.tile.z)};
            key.projection=std::bit_cast<std::array<float,16>>(view.camera.viewProjection);
            if(local) {
                if(rig>=fleet.size() || beam>=fleet[rig].count) throw std::logic_error("Missing shadow beam");
                const auto& source=fleet[rig];
                const auto& b=source.faces[beam];
                key.light={source.id,source.domain,source.lantern ? 0u : b.mount};
                key.face=source.lantern ? beam : 0;
                key.positionRange={b.position.x,b.position.y,b.position.z,b.reach};
                if(++beam==source.count) {++rig;beam=0;}
            } else {
                // Workshop and fleet have disjoint slot layers.
                key.positionRange={lamp.x,lamp.y,lamp.z,lamp.w};
            }
            auto& revisions=key.revisions;
            revisions.push_back(view.casters.count);
            for(const auto& draw:std::span(g.depth.draws).subspan(view.casters.first,view.casters.count)) {
                const auto [first,count]=draw.vertices;
                revisions.insert(revisions.end(),{draw.hall,first,count});
                if(draw.hall) revisions.push_back(hall);
                else if(size_t(first)+count<=vertices.size())
                    revisions.push_back(observe(first,count,std::as_bytes(vertices.subspan(first,count))));
                else key.known=false;
            }
            revisions.push_back(view.character);
            if(view.character) {
                revisions.push_back(observe(UINT32_MAX,0,std::as_bytes(std::span(g.skin))));
                revisions.push_back(g.character.size());
                for(const auto& part:g.character)
                    revisions.insert(revisions.end(),{part.mesh.slot,part.mesh.generation,part.indices.first,part.indices.count});
            }
            const auto& ground=view.ground;
            revisions.push_back(ground.terrain.count);
            if(ground.terrain.count) revisions.push_back(terrain);
            for(const auto& range:std::span(g.scene.terrain).subspan(ground.terrain.first,ground.terrain.count))
                revisions.insert(revisions.end(),{range.first,range.count});
            revisions.push_back(ground.routes.count);
            for(const auto& route:std::span(g.routes).subspan(ground.routes.first,ground.routes.count))
                revisions.insert(revisions.end(),{route.mesh.slot,route.mesh.generation,uint32_t(route.kind),
                    route.vertices.first,route.vertices.count,route.instances.first,route.instances.count});
            if(local) {
                const auto& models=g.scenery[2];
                const auto& crowns=g.scene.crowns[2];
                bool vegetation=!crowns.empty();
                revisions.insert(revisions.end(),{models.size(),crowns.size()});
                if(!models.empty() || !crowns.empty()) revisions.push_back(scenery);
                for(const auto& model:models) {
                    vegetation|=model.kind==InstanceDraw::Kind::plant;
                    revisions.insert(revisions.end(),{model.mesh.slot,model.mesh.generation,uint32_t(model.kind),
                        model.instances.first,model.instances.count});
                }
                for(const auto& crown:crowns)
                    revisions.insert(revisions.end(),{crown.blades,crown.trees,crown.count,crown.retained});
                if(vegetation) {
                    revisions.push_back(alpha);
                    revisions.push_back(foliage);
                    for(auto word:std::bit_cast<std::array<uint32_t,4>>(view.camera.grassWind)) revisions.push_back(word);
                }
            }
            ++counts.local;
            const auto slot=key.slot;
            const bool unchanged=history.stage(std::move(key));
            trials.push_back({slot,texels,unchanged});
            texels+=size_t(slot.side)*slot.side;
            counts.unchanged+=unchanged;
        }
        std::erase_if(streams,[&](const auto& entry){return entry.second.seen!=serial;});
        return counts;
    }
};
}
