namespace railway {
// Buffered vector tiles overlap. Both road and rail networks take only
// the owned interval and weld its projected ends at the tile boundary.
void mappedWays(const world::MapTile& tile,const world::LocalFrame& frame,
                Vector2 centre,float reach,bool rail,auto emit) {
    using R=world::mvt::Routes;
    constexpr float side=world::MapTile::side;
    const auto& data=tile.transport;
    if(!(rail ? tile.rails : tile.roads) || data.empty()) return;
    const auto local=[&](float x,float y) {
        const auto v=frame.toLocal(world::tileCoordinate(tile.key,x/side,y/side));
        return Vector2{float(v.east_m),float(v.north_m)};
    };
    const float scale=std::bit_cast<float>(data[R::header-2]);
    if(Vector2Distance(centre,local(side/2,side/2))>reach+side*scale) return;
    const size_t stop=R::header+3*(tile.roads+tile.rails)+7*(tile.taxiSegments+tile.runwaySegments);
    for(size_t k=R::header;k<stop && k+2<data.size();) {
        const auto a=R::unpack(data[k]),b=R::unpack(data[k+1]);
        const unsigned offset=unsigned(k),flags=data[k+2];
        k+=(flags&(R::taxi|R::runway)) ? 7 : 3;
        if((flags&(R::taxi|R::runway)) || bool(flags&256)!=rail) continue;
        float lo=0,hi=1;
        const auto clip=[&](float start,float delta) {
            if(!delta) return start>=0 && start<side;
            const float s=-start/delta,t=(side-start)/delta;
            lo=std::max(lo,std::min(s,t));
            hi=std::min(hi,std::max(s,t));
            return lo<hi;
        };
        if(!clip(a.x,b.x-a.x) || !clip(a.y,b.y-a.y)) continue;
        const auto at=[&](float t) {
            const float x=std::lerp(a.x,b.x,t),y=std::lerp(a.y,b.y,t);
            return std::pair{local(x,y),std::min({x,y,side-x,side-y})<.001f};
        };
        const auto [p,seamA]=at(lo);
        const auto [q,seamB]=at(hi);
        if(Vector2Distance(centre,p)>reach+Vector2Distance(p,q)) continue;
        emit(p,q,seamA,seamB,offset,flags);
    }
}

// Split buffered vector ways on the tile boundary and pair incident
// half-edges. Reverse digitisation and way breaks must not break a rail.
// At a turnout keep the straightest through route continuous.
struct Routes {
    struct Node { Vector2 p; std::vector<int> ends; };
    // A mapped bridge has no at-grade layer. Preserve this across way
    // stitching without cutting the continuous rail profile at each ramp.
    struct End { int node; std::optional<int> layer; int through=-1; bool used=false; };
    std::vector<Node> nodes;
    std::vector<End> ends;
    std::unordered_multimap<std::uint64_t,int> bins;
    int node(Vector2 p,bool seam) {
        const int x=int(std::floor(p.x)),y=int(std::floor(p.y));
        float distance=seam ? .85f*.85f : .0025f;
        int closest=-1;
        for(int i=x-1;i<=x+1;++i) for(int j=y-1;j<=y+1;++j) {
            auto [it,stop]=bins.equal_range(Network::key(i,j));
            for(;it!=stop;++it) {
                const float d=Vector2DistanceSqr(p,nodes[it->second].p);
                if(d<distance) { distance=d; closest=it->second; }
            }
        }
        if(closest>=0) return closest;
        int id=int(nodes.size());
        bins.emplace(Network::key(x,y),id);
        nodes.push_back({p,{}});
        return id;
    }
    void add(const world::MapTile& tile,const world::LocalFrame& frame,Vector2 centre) {
        mappedWays(tile,frame,centre,preload,true,[&](Vector2 a,Vector2 b,bool seamA,bool seamB,unsigned offset,unsigned flags) {
            const int i=node(a,seamA),j=node(b,seamB);
            if(i==j || std::ranges::any_of(nodes[i].ends,[&](int e){return ends[e^1].node==j;})) return;
            std::optional<int> layer;
            if(!(flags&512)) layer=tile.routeLayer(offset);
            for(int id:{i,j}) {
                nodes[id].ends.push_back(int(ends.size()));
                ends.push_back({id,layer});
            }
        });
    }
    void trace(auto emit) {
        for(const auto& n:nodes) {
            const auto axisAt=[&](int e){ return direction(n.p,nodes[ends[e^1].node].p); };
            for(;;) {
                int a=-1,b=-1;
                float best=n.ends.size()==2 ? .01f : 0.f;
                for(int i:n.ends) if(ends[i].through<0)
                    for(int j:n.ends) if(i<j && ends[j].through<0) {
                        const float alignment=dot(axisAt(i),axisAt(j));
                        if(alignment<best) { best=alignment; a=i; b=j; }
                    }
                if(a<0) break;
                ends[a].through=b;
                ends[b].through=a;
            }
        }
        std::vector<Vector2> path;
        std::vector<std::optional<int>> layers;
        for(bool loop:{false,true}) for(int i=0;i<int(ends.size());++i) {
            if(ends[i].used || (!loop && ends[i].through>=0)) continue;
            path.clear();
            layers.clear();
            path.push_back(nodes[ends[i].node].p);
            for(int e=i;e>=0 && !ends[e].used;e=ends[e^1].through) {
                ends[e].used=ends[e^1].used=true;
                layers.push_back(ends[e].layer);
                path.push_back(nodes[ends[e^1].node].p);
            }
            // A short quantisation stub at a tile seam cannot support
            // a fillet wider than the gauge. Keep the actual termini.
            if(!loop && path.size()>2) {
                size_t n=1;
                for(size_t j=1;j+1<path.size();++j)
                    if(Vector2DistanceSqr(path[j],path[n-1])>=4 &&
                       Vector2DistanceSqr(path[j],path.back())>=4) {
                        layers[n-1]=layers[j-1];
                        path[n++]=path[j];
                    }
                path[n]=path.back();
                layers[n-1]=layers.back();
                layers.resize(n);
                path.resize(n+1);
            }
            emit(path,layers,loop);
        }
    }
};

// One instanced sweep per sleeper bay. x is the fraction between
// shared rings; y and z are actual cross-section dimensions in metres.
void models(Mesh& open,Mesh& embedded) {
    constexpr Vector4 ballast{.29f,.24f,.20f,-26},timber{.21f,.128f,.082f,-26},
        tiePlate{.145f,.127f,.112f,-26},rust{.34f,.192f,.115f,-26},
        steelHead{.68f,.67f,.61f,-26},rubber{.085f,.078f,.070f,-26},
        concrete{.39f,.375f,.34f,-26},edge{.26f,.26f,.25f,-26};
    const auto strip=[](Mesh& mesh,float a,float h,float b,float z,Vector4 paint) {
        quad(mesh,{0,a,h},{1,a,h},{1,b,z},{0,b,z},paint);
    };
    strip(open,-1.85f,-.16f,-1.38f,bed,ballast);
    strip(open,-1.38f,bed,1.38f,bed,ballast);
    strip(open,1.38f,bed,1.85f,-.16f,ballast);
    box(open,{.5f,0,tie-.045f},{.19f,1.29f,.045f},timber);
    for(float side:{-1.f,1.f}) {
        const float y=side*axis;
        box(open,{.5f,y,tie+.005f},{.145f,.15f,.005f},tiePlate);
        for(float sign:{-1.f,1.f})
            box(open,{.5f,y+sign*.09f,tie+.022f},{.067f,.024f,.014f},tiePlate);
        // Flat foot, narrow web and a polished head with bevelled edges.
        for(auto* mesh:{&open,&embedded}) {
            const auto face=[&](float a,float h,float b,float z,Vector4 paint) {
                strip(*mesh,y+a,h,y+b,z,paint);
            };
            if(mesh==&open) {
                face(-.073f,tie+.010f,-.073f,.098f,rust);
                face(-.073f,.098f,-.009f,.113f,rust);
                face(-.009f,.113f,-.009f,.165f,rust);
                face(-.009f,.165f,-head,.176f,rust);
                face(head,.176f,.009f,.165f,rust);
                face(.009f,.165f,.009f,.113f,rust);
                face(.009f,.113f,.073f,.098f,rust);
                face(.073f,.098f,.073f,tie+.010f,rust);
                face(.073f,tie+.010f,-.073f,tie+.010f,tiePlate);
            }
            face(-head,mesh==&open ? .176f : .13f,-head,crown-.006f,tiePlate);
            face(-head,crown-.006f,-.028f,crown,steelHead);
            face(-.028f,crown,.028f,crown,steelHead);
            face(.028f,crown,head,crown-.006f,steelHead);
            face(head,crown-.006f,head,mesh==&open ? .176f : .13f,rust);
        }
        // Inside flange channel and rubber seal, outside shoulder panel
        // tapering into the carriageway rather than a vertical curb.
        const auto band=[&](float a,float h,float b,float z,Vector4 paint) {
            if(side>0) strip(embedded,a,h,b,z,paint);
            else strip(embedded,-b,z,-a,h,paint);
        };
        const float inside=gauge/2-flange;
        band(inside-.035f,panel,inside,panel,rubber);
        band(inside,panel,inside,.13f,rubber);
        band(inside,.13f,gauge/2,.13f,rubber);
        band(axis+head,panel,axis+head+.04f,panel,rubber);
        band(axis+head+.04f,panel,1.08f,panel,concrete);
        band(1.08f,panel,apron,-.025f,edge);
    }
    const float w=gauge/2-flange-.035f;
    strip(embedded,-w,panel,w,panel,concrete);
    // Close the exposed slab ends seen looking down the line. Leave
    // both grooves open all the way through, including the end faces.
    for(float x:{0.f,1.f}) {
        const auto cap=[&](float a,float h,float b,float z) {
            if(x==0) { std::swap(a,b); std::swap(h,z); }
            quad(embedded,{x,a,-.045f},{x,b,-.045f},{x,b,z},{x,a,h},edge);
        };
        cap(flange-gauge/2,panel,gauge/2-flange,panel);
        cap(-apron,-.025f,-1.08f,panel);
        cap(-1.08f,panel,-axis-head,panel);
        cap(axis+head,panel,1.08f,panel);
        cap(1.08f,panel,apron,-.025f);
    }
    // Transverse seal between precast slabs.
    box(embedded,{.015f,0,panel-.004f},{.015f,w,.006f},rubber);
}
}

void EngineScene::gradeRailways() {
    tracks.profile([&](Vector2 p){return terrainHeightAt(meters(p.x,p.y,0))/unitsPerMeter;});
    // At an actual at-grade crossing the embedded slab, not the ballast
    // datum, meets the road. Sample its plane on both sides of the rails.
    // Ease back to the open formation outside each embedded section.
    if(streets.indices.empty()) return;
    for(auto& line:tracks.lines) {
        std::vector<Vector2> correction(line.size());
        std::vector<float> weight(line.size());
        for(int i=0;i<int(line.size());++i) {
            const auto& s=line[i];
            if(!(s.crossing || (i && line[i-1].crossing))) continue;
            const auto street=streets.contact(s.p,unitsPerMeter);
            if(!street || street->material==roads::shoulder) continue;
            const auto side=railway::left(s.forward);
            const auto l=streets.contact(Vector2Add(s.p,side),unitsPerMeter);
            const auto r=streets.contact(Vector2Subtract(s.p,side),unitsPerMeter);
            const float slope=l && r && l->material!=roads::shoulder && r->material!=roads::shoulder ?
                std::clamp(.5f*(l->height-r->height),-.1f,.1f) : s.bank;
            const float dz=street->height+.006f-railway::panel*std::hypot(1.f,slope)-s.z;
            const int reach=std::max(10,int(std::ceil(std::abs(dz)/(.026f*railway::pitch))));
            for(int j=std::max(0,i-reach);j<=std::min(int(line.size())-1,i+reach);++j) {
                const float f=1-std::abs(i-j)/float(reach);
                if(f<=weight[j]) continue;
                weight[j]=f;
                correction[j]=Vector2Scale({dz,slope-s.bank},f*f*(3-2*f));
            }
        }
        for(size_t i=0;i<line.size();++i) {
            line[i].z+=correction[i].x;
            line[i].bank=std::clamp(line[i].bank+correction[i].y,-.1f,.1f);
        }
    }
}

void EngineScene::buildRailways(std::span<const bridge_layout::Panel> panels) {
    using namespace railway;
    tracks={};
    if(terrainLod!=0) return;
    const Vector2 centre=Vector2Scale(gridCenter,1/unitsPerMeter);
    // The local patch snaps by 240 m on each axis. Even on the diagonal
    // the complete detail circle fits before a neighbour takes over.
    static_assert(preload>detail+.708f*terrain::Spline::snap_m);
    Routes routes;
    for(const auto& map:mapWindow) if(map) routes.add(*map,terrainFrame(),centre);
    if(routes.ends.empty()) return;
    // Bin short panels instead of testing every sleeper against every
    // span in a rail yard. Road overpasses must not lift the tracks.
    std::unordered_map<std::uint64_t,std::vector<const bridge_layout::Panel*>> decks;
    for(const auto& part:panels) {
        if(!part.rail || Vector2Distance(part.a,centre)>preload+Vector2Distance(part.a,part.b)+2) continue;
        const auto lo=Vector2Min(part.a,part.b),hi=Vector2Max(part.a,part.b);
        // Include the lateral offset of the rounded track at bends.
        for(int y=Network::cell(lo.y-2);y<=Network::cell(hi.y+2);++y)
            for(int x=Network::cell(lo.x-2);x<=Network::cell(hi.x+2);++x)
                decks[Network::key(x,y)].push_back(&part);
    }
    std::vector<const CrossingSite*> sites;
    for(const auto& site:crossingSites)
        if(Vector2Distance(site.centre,centre)<preload+site.approach+10) sites.push_back(&site);
    routes.trace([&](const auto& points,const auto& layers,bool loop) {
        int last=-2;
        sample(curve(points,loop),centre,[&](int index,Station s) {
            const auto bin=decks.find(Network::key(Network::cell(s.p.x),Network::cell(s.p.y)));
            if(bin!=decks.end()) {
                // Match the same unrounded way as the ground paint cuts.
                // Only the height lookup uses this projection; keep the
                // running rails and wheel contacts on the smooth curve.
                const auto a=points[s.segment],b=points[s.segment+1];
                const auto axis=direction(a,b);
                const auto p=Vector2Add(a,Vector2Scale(axis,std::clamp(dot(Vector2Subtract(s.p,a),axis),
                                                                      0.f,Vector2Distance(a,b))));
                for(const auto* d:bin->second) {
                    const auto v=Vector2Subtract(d->b,d->a);
                    const float length2=Vector2LengthSqr(v);
                    if(std::abs(dot(v,axis))<.96f*std::sqrt(length2)) continue;
                    const float t=std::clamp(dot(Vector2Subtract(p,d->a),v)/length2,0.f,1.f);
                    if(Vector2DistanceSqr(p,Vector2Lerp(d->a,d->b,t))<=1.f)
                        s.deck=std::max(s.deck,std::lerp(d->za,d->zb,t));
                }
            }
            if(s.deck==noDeck && mappedWater(s.p.x,s.p.y).value_or(false)) return;
            if(index!=last+1) tracks.lines.emplace_back();
            auto& line=tracks.lines.back();
            if(!line.empty() && layers[line.back().segment]) {
                auto& a=line.back();
                const auto mid=Vector2Lerp(a.p,s.p,.5f);
                for(const auto* site:sites) {
                    if(site->layer!=*layers[a.segment]) continue;
                    const auto road=site->road;
                    const auto delta=Vector2Subtract(mid,site->centre);
                    const float skew=std::abs(dot(road,a.forward));
                    if(std::abs(dot(delta,road))<=site->approach+apron &&
                       std::abs(dot(delta,left(road)))<=site->width*.5f+apron*skew+.45f) {
                        // Ramp toes can be buried in the terrain. Only
                        // an actual raised deck separates the two ways.
                        const float deck=std::max(a.deck,s.deck);
                        if(deck!=noDeck && deck>terrainHeightAt(meters(mid.x,mid.y,0))/unitsPerMeter+.2f) break;
                        a.crossing=true;
                        break;
                    }
                }
            }
            line.push_back(s);
            last=index;
        });
    });
    std::erase_if(tracks.lines,[](const Line& l){return l.size()<2;});
    gradeRailways();
    tracks.index();
}

void EngineScene::selectRailways(Vector3 eye) {
    const float radius=std::min(localRadius/unitsPerMeter,railway::detail);
    eye=Vector3Scale(eye,1/unitsPerMeter);
    for(const auto& line:tracks.lines) {
        auto start=line.front().ring(unitsPerMeter);
        for(size_t i=1;i<line.size();++i) {
            const auto& a=line[i-1];
            if(Vector3DistanceSqr(eye,{a.p.x,a.p.y,a.z})>radius*radius) {
                start.w=-1;
                continue;
            }
            if(start.w<0) start=a.ring(unitsPerMeter);
            const auto end=line[i].ring(unitsPerMeter);
            batches[a.crossing ? trackCrossing : trackBed].push_back({start,end});
            start=end;
        }
    }
}
