// Gate coordinates: local +X across the carriageway, +Y towards
// approaching traffic. The boom swings in XZ just behind the post.
namespace {
constexpr float hingeHeight=1.1f,hingeOffset=.32f;
float boomAngle(const EngineScene::CrossingSite::Post& post,const world::CrossingGate& state) {
    return std::lerp(85.f*DEG2RAD,post.lowered,state.closure());
}

void crossingModels(Mesh& gate,Mesh& card) {
    // A weathered timber post with an enamel gearbox, brass bell,
    // small flared copper canopy, painted crossbuck and hooded signals.
    constexpr Vector4 wood{.38f,.19f,.085f,-16},iron{.095f,.124f,.13f,-16},
        enamel{.12f,.34f,.30f,-16},cream{.97f,.88f,.66f,-16},
        scarlet{.79f,.135f,.065f,-16},gold{.88f,.55f,.15f,-16};
    box(gate,{0,0,.09f},{.28f,.26f,.26f},iron);
    tube(gate,{0,0,.28f},{0,0,3.8f},.155f,.105f,wood,true,8);
    box(gate,{0,0,.84f},{.24f,.21f,.54f},enamel);
    box(gate,{0,.22f,.84f},{.19f,.021f,.43f},iron);
    for(int i=0;i<4;++i) box(gate,{0,.247f,.57f+i*.084f},{.13f,.016f,.015f},enamel);
    tube(gate,{0,-.27f,hingeHeight},{0,.27f,hingeHeight},.132f,.132f,gold);
    tube(gate,{0,0,1.42f},{0,0,1.59f},.21f,.12f,gold);
    tube(gate,{0,0,1.59f},{0,0,1.68f},.12f,.035f,gold);
    box(gate,{0,0,2.1f},{.64f,.09f,.07f},iron);
    for(float side:{-1.f,1.f}) {
        const float x=side*.42f;
        tube(gate,{x,-.06f,2.1f},{x,.22f,2.1f},.245f,.265f,iron,true,12);
        tube(gate,{x,.221f,2.1f},{x,.255f,2.1f},.21f,.18f,{.52f,.035f,.017f,-18},true,12);
        box(gate,{x,.25f,2.335f},{.235f,.16f,.028f},enamel);
        const auto turn=MatrixRotateY(side*.64f);
        const float y=.17f+side*.046f;
        box(gate,{0,y,3.08f},{1.03f,.04f,.107f},cream,turn);
        for(float tip:{-1.f,1.f}) {
            const auto v=Vector3Transform({.865f*tip,0,0},turn);
            box(gate,{v.x,y+.048f,3.08f+v.z},{.132f,.012f,.106f},scarlet,turn);
        }
    }
    tube(gate,{0,0,3.73f},{0,0,3.85f},.34f,.23f,enamel);
    tube(gate,{0,0,3.85f},{0,0,3.98f},.23f,.025f,gold);
    // Only the longitudinal coordinate is scaled to the road width.
    for(int i=0;i<12;++i) {
        auto stripe=i%2 ? scarlet : cream;
        stripe.w=-17;
        box(gate,{(i+.5f)/12,0,0},{.5f/12,.058f,.082f},stripe);
    }
    box(gate,{-.048f,0,0},{.048f,.112f,.146f},{.12f,.17f,.17f,-17});
    // Baked post + independently pivoting, eye-facing striped ribbon.
    quad(card,{-1,0,-1},{1,0,-1},{1,0,1},{-1,0,1},{0,0,0,-19});
    quad(card,{0,0,-1},{1,0,-1},{1,0,1},{0,0,1},{0,0,0,-20});
}
}

void EngineScene::buildLevelCrossings() {
    crossingSites.clear();
    std::set<CrossingId> placed;
    for(const auto& tile:mapWindow) {
        if(!tile || tile->levelCrossings.empty()) continue;
        const auto local=[&](world::MapTile::Point p) {
            const auto geo=world::tileCoordinate(tile->key,p.x/world::MapTile::side,p.y/world::MapTile::side);
            const auto v=terrainFrame().toLocal(geo);
            return Vector2{float(v.east_m),float(v.north_m)};
        };
        for(const auto& site:tile->levelCrossings) {
            const auto p=site.centre;
            const auto centre=local(p);
            const auto forward=Vector2Normalize(Vector2Subtract(local({p.x+site.road.x,p.y+site.road.y}),centre));
            // OSM can mark a crossing at grade where a generated river
            // approach is now elevated. Never put gates across that ramp.
            const auto base=meters(centre.x,centre.y,0);
            const float floor=terrainHeightAt(base);
            if(std::ranges::any_of(bridges[bridgeDeck],[&](const Instance& deck) {
                const auto a=deck.positionAngle,b=deck.sizeTint;
                const float dx=base.x-a.x,dy=base.y-a.y;
                if(std::max(std::abs(dx),std::abs(dy))>b.x+b.y) return false;
                const float c=std::cos(a.w),s=std::sin(a.w),along=dx*c+dy*s;
                return std::abs(along)<=b.x && std::abs(dy*c-dx*s)<=b.y &&
                       a.z+b.z+along*b.w>floor+.2f*unitsPerMeter;
            })) continue;
            // Both neighbouring tiles can own a buffered endpoint. Use
            // the same identity even when just one tile has arrived.
            const int dx=p.x==world::MapTile::side,dy=p.y==world::MapTile::side;
            const auto id=(CrossingId((tile->key.x+dx)%world::tileSide(tile->key.zoom))<<48)|
                (CrossingId(tile->key.y+dy)<<32)|
                world::mvt::Routes::pack({dx?0.f:p.x,dy?0.f:p.y});
            if(!placed.insert(id).second) continue;
            CrossingSite crossing{id,centre,{}};
            const float reach=site.width+.95f;
            for(int i=0;i<2;++i) {
                const Vector2 road=Vector2Scale(forward,i ? -1.f : 1.f);
                const Vector2 arm{-road.y,road.x};
                const auto foot=Vector2Subtract(Vector2Subtract(centre,Vector2Scale(road,site.approach)),
                                                Vector2Scale(arm,.5f*site.width+.75f));
                const auto tip=Vector2Add(foot,Vector2Scale(arm,reach));
                const float h=terrainHeightAt(meters(foot.x,foot.y,0))/unitsPerMeter;
                const float dh=terrainHeightAt(meters(tip.x,tip.y,0))/unitsPerMeter-h;
                const float pitch=std::clamp(std::atan2(dh,reach),-.15f,.15f);
                crossing.posts[i]={{foot.x,foot.y,h},std::atan2(arm.y,arm.x),reach/std::cos(pitch),pitch};
            }
            crossingSites.push_back(crossing);
        }
    }
}

world::CrossingGate EngineScene::crossingState(CrossingId id) const {
    const auto it=gateStates.find(id);
    return it==gateStates.end() ? world::CrossingGate{} : it->second;
}

bool EngineScene::setCrossingClosed(CrossingId id,bool close) {
    if(std::ranges::find(crossingSites,id,&CrossingSite::id)==crossingSites.end()) return false;
    gateStates[id].request(close);
    gatesChanged=true;
    return true;
}

void EngineScene::toggleNearestCrossing() {
    const CrossingSite* nearest=nullptr;
    float best=80*80;
    for(const auto& site:crossingSites) {
        const float d=Vector2DistanceSqr(site.centre,{truck.x,truck.y});
        if(d<best) { best=d; nearest=&site; }
    }
    if(nearest) setCrossingClosed(nearest->id,!crossingState(nearest->id).requested);
}

void EngineScene::advanceCrossings(float dt) {
    for(auto it=gateStates.begin();it!=gateStates.end();) {
        const auto site=std::ranges::find(crossingSites,it->first,&CrossingSite::id);
        if(site==crossingSites.end()) { it=gateStates.erase(it); continue; }
        auto& gate=it->second;
        const float before=gate.travel;
        // Hold the arms up while a truck is in their swept volume.
        bool occupied=false;
        if(truck.driving && gate.requested && !gate.closed()) for(const auto& p:site->posts) {
            const float dx=truck.x-p.foot.x,dy=truck.y-p.foot.y,c=std::cos(p.yaw),s=std::sin(p.yaw);
            const float a=truck.heading-p.yaw;
            const float half=3.2f*std::abs(std::sin(a))+1.1f*std::abs(std::cos(a));
            occupied|=std::abs(dy*c-dx*s+hingeOffset)<half+.16f &&
                      std::abs(dx*c+dy*s-.5f*p.length)<.5f*p.length+3.4f;
        }
        gate.advance(dt,occupied);
        if(before!=gate.travel) {
            barrierCenter.reset();
            gatesChanged=true;
        }
        if(!gate.active()) it=gateStates.erase(it);
        else ++it;
    }
}

void EngineScene::selectCrossings(Vector3 eye) {
    gatesChanged=false;
    batches[crossingGate].clear();
    batches[crossingCard].clear();
    constexpr float u=unitsPerMeter;
    for(const auto& site:crossingSites) {
        const float d2=Vector3DistanceSqr(eye,meters(site.centre.x,site.centre.y,site.posts[0].foot.z));
        if(d2>=localRadius*localRadius) continue;
        const auto state=crossingState(site.id);
        auto& batch=batches[d2>1000*u*1000*u ? crossingCard : crossingGate];
        for(const auto& post:site.posts) {
            const auto p=Vector3Scale(post.foot,u);
            batch.push_back({{p.x,p.y,p.z,post.yaw},
                             {post.length*u,state.active()?2*u:u,4*u,boomAngle(post,state)}});
        }
    }
}

void EngineScene::crossingBarriers(Vector2 centre) {
    for(const auto& site:crossingSites) for(const auto& post:site.posts) {
        const auto p=post.foot;
        if(Vector2Distance(centre,{p.x,p.y})>18+post.length) continue;
        const float c=std::cos(post.yaw),s=std::sin(post.yaw);
        barriers.push_back({p.x,p.y,p.z+1.9f,c,s,.26f,.24f,2,0});
        const float angle=boomAngle(post,crossingState(site.id));
        const float half=.5f*post.length*std::cos(angle);
        barriers.push_back({p.x+c*half+s*hingeOffset,p.y+s*half-c*hingeOffset,
                            p.z+hingeHeight+.5f*post.length*std::sin(angle),c,s,half,.06f,.085f,std::tan(angle)});
    }
}
