#pragma once
#include "render/pipeline/frame.hpp"
#include "render/scene.hpp"
#include "render/inventory_pose.hpp"
#include "render/inventory_compass.hpp"

namespace SimulatorSandbox::frame_adapter {
inline void characterDraws(std::vector<render::MaterialDraw>& draws,const character::Model& model,uint32_t generation) {
    draws.clear();
    const SimulatorSandbox::character::Material fallback;
    for(const auto& part:model.primitives) {
        const auto slot=part.material>=0 && size_t(part.material)<model.materials.size()
            ? size_t(part.material) : model.materials.size();
        const auto& m=slot<model.materials.size() ? model.materials[slot] : fallback;
        draws.push_back({{0,generation},{uint32_t(slot),generation},{part.firstIndex,part.indexCount},
            {m.baseColor[0],m.baseColor[1],m.baseColor[2],m.baseColor[3]},
            {m.shadeColor[0],m.shadeColor[1],m.shadeColor[2],m.shadingToony},
            {m.emissive[0],m.emissive[1],m.emissive[2],m.shadingShift},
            {m.outlineColor[0],m.outlineColor[1],m.outlineColor[2],m.outlineWidth_m*test_stand::unitsPerMeter}});
    }
}

inline render::ItemTransform placement(Matrix model,inventory::Pose pose,float material,Quaternion toBlade,
                                       Vector4 light,float width,float height) {
    using C=inventory::Compass;
    return {{model.m0,model.m4,model.m8,model.m12},
            {model.m1,model.m5,model.m9,model.m13},
            {model.m2,model.m6,model.m10,model.m14},light,
            {2*pose.scale/width,2*pose.scale/height,1-2*pose.center.y/height,material},
            {2*pose.center.x/width-1,pose.depth,C::pivotZ,C::capBase},toBlade,
            {C::bladeWidth,C::bladeLength,C::capRadius,C::capTop}};
}

// Keep the original body prefix and group each car's four wheel poses
// after it. Scratch indices never point into producer-owned arrays.
inline void vehicles(std::vector<render::Instance>& poses,std::vector<size_t>& scratch,
                     std::span<const Scene::TrafficDraw> cars,auto& groups,const auto& accepts) {
    for(size_t i=0;i<groups.size();++i) {
        const auto first=uint32_t(poses.size());
        scratch.clear();
        for(size_t j=0;j<cars.size();++j) {
            const auto& car=cars[j];
            if(car.model%int(groups.size())!=int(i) || !accepts(j)) continue;
            poses.push_back(car.body);
            scratch.push_back(j);
        }
        groups[i]={first,uint32_t(scratch.size())};
        for(auto j:scratch) poses.insert(poses.end(),cars[j].wheels.begin(),cars[j].wheels.end());
    }
}

inline render::Caster caster(const render::Instance& instance,bool sweep,float sweepBound) {
    const auto p=instance.positionAngle,s=instance.sizeTint;
    return {{p.x,p.y,p.z},sweep ? sweepBound : s.x+s.y+s.z};
}

inline void routes(std::vector<render::RouteDraw>& draws,render::MeshId mesh,uint32_t layer,
                   const auto& upload,const auto& frustum,bool shadow=false) {
    using Kind=render::RouteDraw::Kind;
    const auto& slice=*upload.slice;
    slice.pavement.routeVisible(frustum,shadow,[&](uint32_t start,uint32_t count) {
        draws.push_back({mesh,Kind::pavement,{start,count},{layer+1,1},layer});
    });
    slice.trim.routeVisible(frustum,shadow,[&](uint32_t start,uint32_t count) {
        draws.push_back({mesh,Kind::trim,{uint32_t(upload.vertexCount())+start,count},{layer+1,1},layer});
    });
    slice.structures.routeVisible(frustum,shadow,[&](uint32_t start,uint32_t count) {
        draws.push_back({mesh,Kind::prism,{36*(layer+1),36},{start,count},layer});
    });
}

inline void scenery(std::vector<render::InstanceDraw>& draws,const auto& batches,const auto& layout,
                    const auto& crowns,const auto& batchDistances,const auto& nearOnly,const auto& farOnly,
                    const auto* casters,bool celestial,size_t lod,float from,float to,bool inspection) {
    draws.clear();
    const auto models=nearOnly.size();
    for (std::size_t i=0;i<models;++i) {
        if((i>=Scene::sevenCard && i<=Scene::stakeCard) || (from>0 && !Scene::farBillboard(i))) continue;
        const auto count=uint32_t(batches[i].size());
        const auto skip=!casters && from>0 ? nearOnly[i] : 0u;
        const auto excluded=skip+(from>0 ? 0u : farOnly[i]);
        if(excluded>count || (casters && (*casters)[i]>count))
            throw std::runtime_error("Invalid scenery draw range for model "+std::to_string(i));
        auto visible=casters ? (*casters)[i] : count-excluded;
        if(i>=Scene::bridgeDeck && i<=Scene::signCard &&
           (inspection || i<=Scene::trackCrossing)) visible=0;
        auto first=uint32_t(layout.first(i))+skip;
        if(!casters && i>=Scene::solidTree && i<Scene::treeCard) {
            const auto& batch=crowns[i-Scene::solidTree];
            first=batch.woodStart;
            visible=batch.trees;
        }
        auto model=i;
        if(casters && !celestial && i==Scene::treeCard) model=Scene::shadowTree;
        if(lod>0) {
            if(i>=Scene::solidTree && i<Scene::treeCard) model=Scene::treeCard;
        }
        if (visible && (casters || (batchDistances[i].y>=from && batchDistances[i].x<=to))) {
            // The two-sided cutout pipeline serves instanced branches,
            // loose leaves and directional cards.
            const bool plant=(model>=Scene::solidTree && model<=Scene::treeCard) ||
                             model==Scene::leafQuad;
            const bool grass=model>=Scene::grassClose;
            using Kind=render::InstanceDraw::Kind;
            draws.push_back({{uint32_t(model),1},plant ? Kind::plant : grass ? Kind::grass : Kind::solid,
                             {first,visible}});
        }
    }
}
}
