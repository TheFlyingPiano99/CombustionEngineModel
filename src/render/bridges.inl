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
        float water=-1e9f;
        for(size_t i=1;i<path.size();++i) {
            float length=Vector2Distance(path[i-1],path[i]);
            stations.push_back(stations.back()+length);
            int samples=1+int(length/6);
            for(int j=0;j<=samples;++j)
                water=std::max(water,height(Vector2Lerp(path[i-1],path[i],float(j)/samples)));
        }
        float length=stations.back();
        if(length<(s.tagged ? 1.f : 3.f)) continue;
        auto point=[&](float t) {
            auto i=std::min<size_t>(path.size()-1,std::upper_bound(stations.begin(),stations.end(),t)-stations.begin());
            return Vector2Lerp(path[i-1],path[i],(t-stations[i-1])/std::max(.001f,stations[i]-stations[i-1]));
        };
        auto middle=point(length*.5f);
        if(Vector2Distance(middle,{observer.x/unitsPerMeter,observer.y/unitsPerMeter})>
           localRadius/unitsPerMeter+.5f*length+1500) continue;
        // Danube Commission clearance envelope (150 x 10 m), exceeding
        // the AGN 9.10 m container route target. No high-water gauge is
        // available: use the highest sampled surface plus a 0.6 m margin.
        constexpr float opening=150.f, clearance=10.f;
        const float width=float(s.width)+1.2f;
        const float deck=water+clearance+.6f+1.6f;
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
            member(bridgePier,p,a,(foot+deck-2.2f)*.5f,3,bank?width:width*.56f,deck-2.2f-foot);
            member(bridgePier,p,a,deck-1.91f,3.8f,width,.64f);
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
                member(bridgeSteel,p,angle,z-1,len+.10f,.43f,1.2f,grade);
                member(bridgeSteel,p,angle,z+.31f,len+.06f,.34f,.62f,grade);
                if(overWater) {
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
        // Ease onto the deck from the dry side of each abutment. Follow
        // nearby matching centre lines as the road bends away from the bank.
        for(int end=0;end<2;++end) {
            Vector2 p=end?path.back():path.front();
            auto d=direction(point(end?std::max(0.f,length-5):std::min(5.f,length)),p);
            float z=deck;
            const float grade=s.rail?.022f:.055f;
            for(int j=0;j<110;++j) {
                Vector2 q=Vector2Add(p,Vector2Scale(d,14));
                auto geo=locationAt(meters(q.x,q.y,0));
                auto k=world::tileFor(geo,world::StreamPolicy{}.localZoom-2);
                auto& tile=mapWindow[Tile::slot(k)];
                if(tile && tile->key==k && !tile->transport.empty()) {
                    auto uv=world::tileUv(k,geo);
                    const auto& data=tile->transport;
                    Vector2 px{float(uv[0]*Tile::side),float(uv[1]*Tile::side)};
                    auto range=data[std::clamp(int(px.y/4),0,127)*128+std::clamp(int(px.x/4),0,127)];
                    float scale=std::bit_cast<float>(data[Tile::bins*Tile::bins]),best=5;
                    auto offset=[&](unsigned packed) {
                        auto v=world::mvt::Routes::unpack(packed);
                        return Vector2{(v.x-px.x)*scale,(px.y-v.y)*scale};
                    };
                    Vector2 correction{};
                    for(unsigned h=0;h<(range&255);++h) {
                        unsigned at=data[(range>>8)+h];
                        if(bool(data[at+2]&256)!=s.rail) continue;
                        auto a=offset(data[at]),b=offset(data[at+1]),axis=direction(a,b);
                        if(std::abs(Vector2DotProduct(axis,d))<.80f) continue;
                        auto e=Vector2Add(a,Vector2Scale(axis,std::clamp(-Vector2DotProduct(a,axis),0.f,Vector2Distance(a,b))));
                        if(Vector2Length(e)<best) { best=Vector2Length(e); correction=e; }
                    }
                    q=Vector2Add(q,correction);
                }
                float ground=height(q)+.025f;
                float next=z-grade*Vector2Distance(p,q)*std::min(1.f,(j+.5f)/3.f);
                bool done=next<=ground;
                if(done) next=std::min(z,ground);
                panel(p,q,z,next,false,j);
                d=direction(p,q);
                p=q; z=next;
                if(done) break;
                if(j%3==2) member(bridgePier,p,std::atan2(d.y,d.x),(ground+z-2)*.5f,2.1f,width*.75f,z-ground+1.1f);
            }
        }
    }
}
