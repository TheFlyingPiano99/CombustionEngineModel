// Centre lines and elevations here are local metres. Only the final
// instance transforms are in renderer units.
void EngineScene::buildBridges() {
    using Tile=world::MapTile;
    struct Span { std::vector<Vector2> line; unsigned width; bool rail,tagged; };
    std::vector<Span> spans;
    for(const auto& tile:mapWindow) {
        if(!tile || tile->crossings.empty()) continue;
        auto local=[&](Tile::Point p) {
            auto geo=world::tileCoordinate(tile->key,p.x/Tile::side,p.y/Tile::side);
            auto q=terrainFrame().toLocal(geo);
            return Vector2{float(q.east_m),float(q.north_m)};
        };
        for(const auto& crossing:tile->crossings) {
            if(crossing.line.size()<2) continue;
            Span s{{},crossing.width,crossing.rail,crossing.tagged};
            for(auto p:crossing.line) {
                auto q=local(p);
                if(s.line.empty() || Vector2Distance(q,s.line.back())>.05f) s.line.push_back(q);
            }
            if(s.line.size()>1) spans.push_back(std::move(s));
        }
    }
    // Rejoin way splits and tile seams before choosing a navigation span.
    // Parallel tracks must not become one another's approaches.
    using Key=std::pair<int,int>;
    auto key=[](Vector2 p){return Key{int(std::floor(p.x/2)),int(std::floor(p.y/2))};};
    std::multimap<Key,size_t> ends;
    for(size_t i=0;i<spans.size();++i) {
        ends.emplace(key(spans[i].line.front()),i);
        ends.emplace(key(spans[i].line.back()),i);
    }
    auto direction=[](Vector2 a,Vector2 b){return Vector2Normalize(Vector2Subtract(b,a));};
    auto height=[&](Vector2 p){return terrainHeightAt(meters(p.x,p.y,0))/unitsPerMeter;};
    auto wet=[&](Vector2 p){return mappedWater(p.x,p.y);};
    // Walk the indexed route from the current point, not the nearest
    // road to a projected ramp tip. Stop at vertices so a bend, dead end
    // or a gap in the stream cannot turn into an invented straight road.
    auto advance=[&](Vector2 p,Vector2 d,bool rail)->std::optional<Vector2> {
        using Routes=world::mvt::Routes;
        auto probe=Vector2Add(p,Vector2Scale(d,.5f));
        auto geo=locationAt(meters(probe.x,probe.y,0));
        auto k=world::tileFor(geo,world::StreamPolicy{}.localZoom-2);
        const auto& tile=mapWindow[Tile::slot(k)];
        if(!tile || tile->key!=k || tile->transport.empty()) return {};
        const auto& data=tile->transport;
        auto uv=world::tileUv(k,geo);
        Vector2 px{float(uv[0]*Tile::side),float(uv[1]*Tile::side)};
        auto bin=[](float x){return std::clamp(int(x*Tile::bins/Tile::side),0,Tile::bins-1);};
        auto range=data[bin(px.y)*Tile::bins+bin(px.x)];
        float scale=std::bit_cast<float>(data[Routes::header-2]);
        auto local=[&](unsigned packed) {
            auto v=Routes::unpack(packed);
            return Vector2{probe.x+(v.x-px.x)*scale,probe.y+(px.y-v.y)*scale};
        };
        std::optional<Vector2> next;
        float best=1e9f;
        for(unsigned h=0;h<(range&255);++h) {
            unsigned at=data[(range>>8)+h],flags=data[at+2];
            if((flags&(Routes::taxi|Routes::runway)) || bool(flags&256)!=rail) continue;
            auto a=local(data[at]),b=local(data[at+1]);
            if(Vector2DotProduct(Vector2Subtract(b,a),d)<0) std::swap(a,b);
            auto axis=direction(a,b);
            float alignment=Vector2DotProduct(axis,d);
            if(alignment<.85f) continue;
            float along=std::max(0.f,Vector2DotProduct(Vector2Subtract(p,a),axis));
            float remaining=Vector2Distance(a,b)-along;
            if(remaining<.2f) continue;
            auto start=Vector2Add(a,Vector2Scale(axis,along));
            float gap=Vector2Distance(p,start);
            float score=gap+4*(1-alignment);
            if(gap>1.f || score>=best) continue;
            auto q=Vector2Add(start,Vector2Scale(axis,std::min(12.f,remaining)));
            if(Vector2DotProduct(Vector2Subtract(q,p),d)<.15f) continue;
            next=q;
            best=score;
        }
        return next;
    };
    for(size_t index=0;index<spans.size();++index) {
        auto& s=spans[index];
        auto& path=s.line;
        if(path.empty()) continue;
        for(int end=0;end<2;++end) {
            std::ranges::reverse(path);
            for(;;) {
                Vector2 p=path.back(),dir=direction(path[path.size()-2],p);
                auto [x,y]=key(p);
                size_t match=spans.size();
                float best=1.6f;
                bool flip=false;
                for(int i=x-1;i<=x+1;++i) for(int j=y-1;j<=y+1;++j) {
                    auto [it,last]=ends.equal_range({i,j});
                    for(;it!=last;++it) {
                        auto& other=spans[it->second];
                        auto& q=other.line;
                        if(it->second<=index || q.empty() || other.rail!=s.rail) continue;
                        bool reverse=Vector2Distance(p,q.front())>Vector2Distance(p,q.back());
                        float gap=Vector2Distance(p,reverse?q.back():q.front());
                        if(gap>=best) continue;
                        auto out=reverse ? direction(q.back(),q[q.size()-2]) : direction(q.front(),q[1]);
                        if(Vector2DotProduct(dir,out)<.78f) continue;
                        match=it->second; flip=reverse; best=gap;
                    }
                }
                if(match==spans.size()) break;
                auto& q=spans[match].line;
                if(flip) std::ranges::reverse(q);
                path.insert(path.end(),q.begin()+1,q.end());
                q.clear();
                s.tagged|=spans[match].tagged;
            }
        }
        std::vector<float> stations{0};
        for(size_t i=1;i<path.size();++i) {
            float length=Vector2Distance(path[i-1],path[i]);
            stations.push_back(stations.back()+length);
        }
        float length=stations.back();
        const float cell=4*tileWidth_m/Tile::side;
        const float width=float(s.width)+1.2f;
        if(length<(s.tagged ? 2.f : std::max({12.f,2*cell,width}))) continue;
        auto point=[&](float t) {
            auto i=std::min<size_t>(path.size()-1,std::upper_bound(stations.begin(),stations.end(),t)-stations.begin());
            return Vector2Lerp(path[i-1],path[i],(t-stations[i-1])/std::max(.001f,stations[i]-stations[i-1]));
        };
        auto middle=point(length*.5f);
        if(Vector2Distance(middle,{observer.x/unitsPerMeter,observer.y/unitsPerMeter})>
           localRadius/unitsPerMeter+.5f*length+800) continue;
        // A tile cut or a pier ending in open water is not a second bank.
        // Unknown neighbouring tiles are not evidence of dry land.
        auto outward=[&](bool end) {
            return direction(point(end?std::max(0.f,length-5):std::min(5.f,length)),end?path.back():path.front());
        };
        auto bank=[&](bool end) {
            auto p=end?path.back():path.front();
            return wet(Vector2Add(p,Vector2Scale(outward(end),std::max(2.f,.75f*cell))))==false;
        };
        if(!bank(false) || !bank(true) || wet(middle)!=true) continue;
        // A rasterized drain or a road grazing the shoreline can have a
        // long wet centreline. For inferred spans insist on a channel
        // continuing past both sides of the deck, not just under it.
        if(!s.tagged) {
            auto axis=direction(point(.4f*length),point(.6f*length));
            auto offset=Vector2Scale({-axis.y,axis.x},.5f*width+cell);
            if(wet(Vector2Add(middle,offset))!=true || wet(Vector2Subtract(middle,offset))!=true) continue;
        }
        float water=height(middle);
        for(float t=3;t<length;t+=6) water=std::max(water,height(point(t)));
        // Danube Commission clearance envelope (150 x 10 m), exceeding
        // the AGN 9.10 m container route target. No high-water gauge is
        // available: use the highest sampled surface plus a 0.6 m margin.
        constexpr float opening=150.f, clearance=10.f;
        // Small streams need a low slab, not river-scale towers and ramps.
        float river=std::clamp((length-15.f)/85.f,0.f,1.f);
        const float girder=std::lerp(.46f,1.6f,river);
        const float deck=water+std::lerp(.75f,clearance+.6f,river)+girder;
        auto member=[&](SceneryLod type,Vector2 p,float angle,float z,float l,float w,float h,float grade=0.f) {
            if(h<=0 || l<=0) return;
            auto pos=meters(p.x,p.y,z);
            auto half=meters(.5f*l,.5f*w,.5f*h);
            bridges[type].push_back({{pos.x,pos.y,pos.z,angle},{half.x,half.y,half.z,grade}});
        };
        auto support=[&](float t,bool bank) {
            auto p=point(t);
            auto d=direction(point(std::max(0.f,t-1)),point(std::min(length,t+1)));
            float a=std::atan2(d.y,d.x);
            if(bank) p=Vector2Add(p,Vector2Scale(d,t==0 ? -1.5f : 1.5f));
            float foot=height(p)-3;
            member(bridgePier,p,a,(foot+deck-girder-.6f)*.5f,3,bank?width:width*.56f,deck-girder-.6f-foot);
            member(bridgePier,p,a,deck-girder-.31f,3.8f,width,.64f);
            if(!bank) member(bridgePier,p,a,height(p),4.6f,width*.74f,2.4f);
        };
        support(0,true);
        support(length,true);
        // Reserve the middle channel, then divide both flanks evenly.
        int sideSpans=int(std::ceil((length-opening-5.f)/150.f));
        float flank=(length-opening-5.f)*.5f;
        if(flank>=24) for(int i=1;i<=sideSpans;++i) {
            float t=flank*i/sideSpans;
            support(t,false);
            support(length-t,false);
        }
        auto panel=[&](Vector2 a,Vector2 b,float za,float zb,bool overWater,int number) {
            float len=Vector2Distance(a,b);
            if(len<.05f) return;
            auto d=direction(a,b);
            float angle=std::atan2(d.y,d.x),grade=(zb-za)/len,z=(za+zb)*.5f;
            auto across=[&](float y){return Vector2Add(Vector2Lerp(a,b,.5f),{-d.y*y,d.x*y});};
            member(bridgeDeck,across(0),angle,z-.23f,len+.08f,width,.46f,grade);
            for(float sign:{-1.f,1.f}) {
                auto p=across(sign*(width*.5f-.24f));
                member(bridgeSteel,p,angle,z-.5f*(girder+.4f),len+.10f,.43f,girder-.4f,grade);
                // Only the continuous side barriers stop vehicles. The
                // bridgeRail pair below represents running rails for trains.
                member(bridgeGuard,p,angle,z+.31f,len+.06f,.34f,.62f,grade);
                if(overWater && length>=60) {
                    member(bridgeSteel,p,angle,z+3.7f,len+.12f,.29f,.32f);
                    member(bridgeSteel,p,angle,z+2.1f,len,.22f,.40f,(number%2?3.2f:-3.2f)/len);
                    member(bridgeSteel,Vector2Subtract(p,Vector2Scale(d,len*.5f)),angle,z+2.1f,.26f,.26f,3.2f);
                }
                if(s.rail) member(bridgeRail,across(.72f*sign),angle,z+.082f,len+.05f,.14f,.164f,grade);
            }
            if(!s.rail && s.width>=6) member(roadStripe,across(0),angle,z+.018f,len*.62f,.14f,.035f,grade);
        };
        int number=0;
        for(size_t i=1;i<path.size();++i) {
            int n=std::max(1,int(std::ceil((stations[i]-stations[i-1])/10.f)));
            for(int j=0;j<n;++j)
                panel(Vector2Lerp(path[i-1],path[i],float(j)/n),Vector2Lerp(path[i-1],path[i],float(j+1)/n),
                      deck,deck,true,number++);
        }
        // Plan first: only emit a ramp if it can meet dry ground on
        // connected transport. Otherwise terminate at the abutment.
        struct Station { Vector2 p; float z,ground; };
        for(int end=0;end<2;++end) {
            Vector2 p=end?path.back():path.front();
            auto d=outward(end);
            const float grade=s.rail?.022f:.055f;
            float run=0,z=deck;
            std::vector<Station> ramp;
            const float limit=(deck-water+4.f)/grade+18.f;
            while(run<limit) {
                auto q=advance(p,d,s.rail);
                if(!q || wet(*q)!=false || wet(Vector2Lerp(p,*q,.5f))!=false) break;
                float step=Vector2Distance(p,*q);
                float ground=height(*q)+.025f;
                z-=grade*step*std::min(1.f,(run+.5f*step)/36.f);
                run+=step;
                ramp.push_back({*q,z,ground});
                d=direction(p,*q);
                p=*q;
                if(z<=ground) break;
            }
            if(ramp.empty() || z>ramp.back().ground) continue;
            p=end?path.back():path.front();
            z=deck;
            float spacing=0;
            for(const auto& step:ramp) {
                float next=std::min(z,std::max(step.z,step.ground));
                panel(p,step.p,z,next,false,0);
                spacing+=Vector2Distance(p,step.p);
                if(spacing>=36 && next>step.ground+1.6f) {
                    auto axis=direction(p,step.p);
                    member(bridgePier,step.p,std::atan2(axis.y,axis.x),(step.ground+next-2)*.5f,
                           2.1f,width*.75f,next-step.ground+1.1f);
                    spacing=0;
                }
                p=step.p;
                z=next;
            }
        }
    }
}
