#include "render/road_decks.hpp"

void EngineScene::gradeRoads() {
    // Match the triangles that could otherwise show through the wearing
    // course, not a second interpolation of the source elevation raster.
    const auto inspect=[&](std::vector<float>& raise) {
        const auto indices=terrainIndices();
        const auto native=nativeVertices();
        const auto point=[&](size_t k) {
            const auto i=indices.empty() ? k : indices[k];
            const auto& v=i<terrainVertices().size() ? terrainVertices()[i] : native[i-terrainVertices().size()];
            return Vector3{v.position.x,v.position.y,v.solidHeight()};
        };
        // Walk only the resident fine rows. On native terrain use the
        // actual draw indices, including its zipper to the outer lattice.
        const int first=terrainCells/2-innerCells,last=terrainCells/2+innerCells;
        const auto patch=streets.patch;
        for(int y=first;y<last;++y) {
            if(terrainCancel.stop_requested()) return;
            const size_t start=indices.empty() ? 6*(y*terrainCells+first) : nativeTerrain->rows[y];
            const size_t stop=indices.empty() ? 6*(y*terrainCells+last) : nativeTerrain->rows[y+1];
            for(size_t k=start;k<stop;k+=3) {
                const auto p=point(k);
                if(std::max(std::abs(p.x-patch.x),std::abs(p.y-patch.y))>patch.w+64*unitsPerMeter) continue;
                streets.clearTerrain(p,point(k+1),point(k+2),unitsPerMeter,raise);
            }
        }
    };
    streets.grade([&](Vector2 p) {
        return solidHeightAt(meters(p.x,p.y,0))/unitsPerMeter;
    },unitsPerMeter,inspect,limitRoadSlope);
}

void EngineScene::buildRoads(std::span<const bridge_layout::Strip> panels,std::span<const bridge_layout::Ring> landings) {
    using namespace railway;
    streets={};
    trafficRoads.reset();
    trafficScenery.reset();
    if(terrainLod!=0 || !terrainCenter || terrainCenter->zoom!=world::StreamPolicy{}.localZoom) return;
    const auto eye=Vector3Scale(observer,1/unitsPerMeter);
    const Vector2 centre{eye.x,eye.y};
    const float radius=terrainDetail.fine_m(),reach=radius+32;
    const auto layoutWays=[&](roads::Plan& plan,float extent) {
        roads::DeckIndex decks(panels,centre,extent);
        for(const auto& r:landings) if(Vector2Distance(centre,r.p)<extent) plan.ports.push_back(r);
        for(const auto& map:mapWindow) if(map && map->roads) {
            if(terrainCancel.stop_requested()) return;
            mappedWays(*map,terrainFrame(),centre,extent,false,
                [&](Vector2 a,Vector2 b,bool seamA,bool seamB,unsigned offset,unsigned flags) {
                    const auto p=Vector2Subtract(a,centre),d=Vector2Subtract(b,a);
                    const float t=std::clamp(-dot(p,d)/std::max(.0001f,dot(d,d)),0.f,1.f);
                    if(Vector2LengthSqr(Vector2Add(p,Vector2Scale(d,t)))>extent*extent) return;
                    // A bridge tag alone is not proof of a constructed deck,
                    // but must not turn a crossing below it into a junction.
                    const int layer=(flags&512) ? std::numeric_limits<int>::max() : map->routeLayer(offset);
                    const auto first=plan.ways.size();
                    decks.add(plan,a,b,.5f*(flags&255),layer,bool(flags&world::mvt::Routes::soft),seamA,seamB);
                    const auto found=map->roadRules.find(offset);
                    const auto rule=found==map->roadRules.end() ? world::mvt::RoadRule{} : found->second;
                    const auto policy=traffic::rules(world::tileCenter(map->key));
                    // Use the lower urban default where the map gives no limit.
                    const int fallback=rule.motorway ? policy.motorway : policy.city;
                    const int limit=rule.limit ? rule.limit : (policy.miles ? -fallback : fallback);
                    for(size_t i=first;i<plan.ways.size();++i) {
                        plan.ways[i].speed=limit<0 ? -limit*.44704f : limit ? limit/3.6f : 30.f;
                        plan.ways[i].direction=rule.direction ? rule.direction : int(rule.circle);
                    }
                });
        }
    };
    // Traffic destinations must be kilometres apart even when the FPS
    // governor shrinks the tessellated road patch to just 560 m. Reuse
    // the same topology, bends and bridge landings, without grading or
    // generating triangles for the outer lanes.
    constexpr float district=4200;
    {
        roads::Plan districtPlan;
        layoutWays(districtPlan,district);
        if(terrainCancel.stop_requested()) return;
        if(!districtPlan.ways.empty()) {
            roads::Mesh<EngineSceneVertex> network;
            network.layout(districtPlan,centre,district,[&](Vector2 p,Vector2) {
                return Vector2DistanceSqr(p,centre)>district*district || terrainCancel.stop_requested();
            },6.f);
            for(const auto& deck:panels)
                if(Vector2DistanceSqr(centre,deck.a.p)<district*district) network.roadDecks.push_back(deck);
            if(terrainCancel.stop_requested()) return;
            buildTrafficRoads(network);
        }
    }
    roads::Plan plan;
    layoutWays(plan,reach);
    if(plan.ways.empty()) return;
    streets.layout(plan,centre,reach,[&](Vector2 p,Vector2) {
        if(terrainCancel.stop_requested()) return true;
        const auto pos=meters(p.x,p.y,0);
        const float h=groundHeight(pos,nullptr)/unitsPerMeter;
        if(Vector3DistanceSqr(eye,{p.x,p.y,h})>reach*reach) return true;
        return mappedWater(p.x,p.y).value_or(false);
    });
    if(streets.lines.empty() || terrainCancel.stop_requested()) return;
    for(const auto& deck:panels)
        if(Vector2DistanceSqr(centre,deck.a.p)<reach*reach) streets.roadDecks.push_back(deck);
    streets.patch={observer.x,observer.y,observer.z,radius*unitsPerMeter};
    // A bridge-only job borrows the height field, not the live vertex
    // buffer. Fit its new topology on publication against the current mesh.
    if(!terrainMeshDirty) gradeRoads();
}
