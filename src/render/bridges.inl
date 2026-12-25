#include "render/ramp_cuts.hpp"
#include "render/ramp_survey.hpp"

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
    // Resolve through carriageways before shorter service links that
    // share one of their nodes, independent of provider feature order.
    std::stable_sort(spans.begin(),spans.end(),[](const auto& a,const auto& b){return a.width>b.width;});
    using Key=std::pair<int,int>;
    auto key=[](Vector2 p){return Key{int(std::floor(p.x/2)),int(std::floor(p.y/2))};};
    std::multimap<Key,size_t> ends;
    for(size_t i=0;i<spans.size();++i) {
        ends.emplace(key(spans[i].line.front()),i);
        ends.emplace(key(spans[i].line.back()),i);
    }
    using bridge_layout::direction;

    auto height=[&](Vector2 p){return terrainHeightAt(meters(p.x,p.y,0))/unitsPerMeter;};
    // Crossings were cut against the vector shoreline. Use that same
    // boundary for route tracing: a water-level change or a DEM blend
    // can submerge an abutment, but must not delete or move a bridge.
    const auto wet=[&](Vector2 p)->std::optional<bool> {
        const auto geo=locationAt(meters(p.x,p.y,0));
        const auto key=world::tileFor(geo,world::StreamPolicy{}.localZoom-2);
        const auto& map=mapWindow[Tile::slot(key)];
        if(!map || map->key!=key) return {};
        const auto uv=world::tileUv(key,geo);
        return world::waterCoverage(mapWindow,*map,float(uv[0]*Tile::side),float(uv[1]*Tile::side))>=.5f;
    };
    // Walk the indexed route from the current point, not the nearest
    // road to a projected ramp tip. Stop at vertices so a bend, dead end
    // or a gap in the stream cannot turn into an invented straight road.
    auto advance=[&](Vector2 p,Vector2 d,bool rail,float* snappedWidth=nullptr,bool dry=false,
                     float stride=6.f)->std::optional<Vector2> {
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
            if((dry || snappedWidth) && (flags&(512|Routes::levelCrossing))) continue;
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
            if(score>=best) continue;
            if(snappedWidth) {
                if(gap>(flags&255)*.5f+2.f) continue;
                *snappedWidth=float(flags&255)+1.2f;
                next=start;
                best=score;
                continue;
            }
            if(gap>1.f) continue;
            auto q=Vector2Add(start,Vector2Scale(axis,std::min(stride,remaining)));
            if(Vector2DotProduct(Vector2Subtract(q,p),d)<.15f) continue;
            next=q;
            best=score;
        }
        return next;
    };
    auto member=[&](SceneryLod type,Vector2 p,float angle,float z,float l,float w,float h,float grade=0.f) {
        if(h<=0 || l<=0) return;
        auto pos=meters(p.x,p.y,z);
        auto half=meters(.5f*l,.5f*w,.5f*h);
        bridges[type].push_back({{pos.x,pos.y,pos.z,angle},{half.x,half.y,half.z,grade}});
    };
    std::vector<bridge_layout::Panel> panels;
    std::vector<bridge_layout::StoneSpan> masonrySpans;
    auto panel=[&](float width,bool rail,float girder,bool truss,
                   Vector2 a,Vector2 b,float za,float zb,int number,
                   bool stone=false) {
        if(Vector2DistanceSqr(a,b)<.05f*.05f) return;
        panels.push_back({width,rail,girder,truss,a,b,za,zb,number,stone});
    };
    constexpr float railStripHeight=.04f;
    struct Station { Vector2 p; float z,ground,run,low; };
    struct Approach {
        float width,girder;
        bool rail,landed,joined;
        std::vector<Station> steps;
        bool stone=false;
    };
    std::vector<Approach> approaches;
    for(size_t index=0;index<spans.size();++index) {
        if(terrainCancel.stop_requested()) return;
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
        // Classify the entire crossing, not individual map segments.
        const bool stone=length<=40.f;
        float river=std::clamp((length-15.f)/85.f,0.f,1.f);
        const float girder=stone ? .46f : std::lerp(.46f,1.6f,river);
        // A high bank must not poke through the first metres of the span.
        // The channel clearance is a minimum, not a fixed road elevation.
        const float rise=stone ? std::min(1.95f,.95f+.033f*length) :
                               std::lerp(.75f,clearance+.6f,river)+girder;
        const float deck=std::max({water+rise,height(path.front()),height(path.back())});
        // Plan the landings before emitting the span. On stone bridges the
        // road starts its descent at midspan, not at a flat deck's edge.
        bridge_layout::DeckDescent descents[2];
        bool bareBank[2]{};
        const float halfSpan=.5f*length;
        for(int end=0;end<2;++end) {
            const auto start=end?path.back():path.front();
            Vector2 p=start;
            auto d=outward(end);
            const float grade=s.rail?.022f:.055f;
            const float maxGrade=s.rail?.0395f:.119f;
            // Walk one third the distance per design station on masonry.
            // Use this compressed trace only to find the toe, never as the
            // actual road grade. Sample both shoulders on the real route.
            const float compression=stone ? 3.f : 1.f;
            float run=0,z=deck;
            std::vector<Station> ramp;
            const float limit=std::min(900.f,(deck-water+12.f)/grade+40.f);
            bool landed=false;
            while(run<limit) {
                auto q=advance(p,d,s.rail,nullptr,false,6.f/compression);
                if(!q || wet(*q)!=false || wet(Vector2Lerp(p,*q,.5f))!=false) break;
                float step=Vector2Distance(p,*q);
                const auto axis=direction(p,*q);
                const float ground=height(*q);
                float low=ground;
                for(float f:{-.5f,-.25f,.25f,.5f})
                    low=std::min(low,height({q->x-axis.y*f*width,q->y+axis.x*f*width}));
                const float toe=std::clamp(std::sqrt(std::max(0.f,z-low)/(12*grade)),.2f,1.f);
                z-=grade*step*compression*std::min(toe,compression*(run+.5f*step)/(stone ? 12.f : 36.f));
                run+=step;
                ramp.push_back({*q,z,ground,run,low});
                d=axis;
                p=*q;
                // Keep some easing even on a falling bank or a rail line
                // where a strict third would exceed the permitted grade.
                if(z<=low-.04f && (!stone || deck-low+.04f<=.9f*maxGrade*(halfSpan+run))) {
                    landed=true;
                    break;
                }
            }
            if(stone && !ramp.empty()) {
                // A short mapped road may end before the nominal toe.
                // Keep an unlanded trace available for joining a viaduct.
                const float total=halfSpan+ramp.back().run;
                const float drop=std::max(0.f,deck-ramp.back().low+.04f);
                if(drop<maxGrade*total) {
                    landed=true;
                    descents[end]={total,drop,std::min(.5f*total,total-drop/maxGrade)};
                    for(auto& step:ramp) step.z=deck-descents[end].fall(halfSpan+step.run);
                }
            }
            if(stone && !landed) {
                // Where the source way ends at the water or joins another
                // span, round off within the bank instead of inventing a
                // road on land. Meet the abutment with zero grade.
                const float drop=std::clamp(deck-height(start),0.f,.5f*maxGrade*halfSpan);
                descents[end]={halfSpan,drop,.5f*halfSpan};
            }
            const float bankZ=deck-descents[end].fall(halfSpan);
            if(ramp.empty()) {
                // A low span can meet a T directly. An exposed high end
                // without a descent is not a landing on the road below.
                bareBank[end]=std::abs(bankZ-height(start))<.85f;
                continue;
            }
            ramp.insert(ramp.begin(),Station{start,bankZ,height(start),0,0});
            approaches.push_back({width,girder,s.rail,landed,false,std::move(ramp),stone});
        }
        const auto roadZ=[&](float t) {
            return deck-descents[t>halfSpan].fall(std::abs(t-halfSpan));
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
        if(!stone) {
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
        }
        const auto first=panels.size();
        int number=0;
        for(size_t i=1;i<path.size();++i) {
            // Short chords resolve the vertical curve for the deck,
            // stripes, parapets, wheel contacts and distant impostors.
            const float segment=stations[i]-stations[i-1];
            int n=std::max(1,int(std::ceil(segment/(stone ? 2.f : 10.f))));

            auto a=path[i-1];
            float za=roadZ(stations[i-1]);
            for(int j=1;j<=n;++j) {
                const auto b=j==n ? path[i] : Vector2Lerp(path[i-1],path[i],float(j)/n);
                const float zb=roadZ(j==n ? stations[i] : stations[i-1]+segment*j/n);
                panel(width,s.rail,girder,length>=60,a,b,za,zb,number++,stone);
                a=b;
                za=zb;
            }
        }
        if(panels.size()==first) continue;
        panels[first].landingA=bareBank[0];
        panels.back().landingB=bareBank[1];
        if(stone) masonrySpans.push_back({first,panels.size(),int(std::ceil(length/9.f))});
    }
    // Each approach owns its full trace, including an unlanded end. Where
    // opposing traces overlap on the same road, replace both descents with
    // one continuous viaduct. Use spatial buckets, not an all-pairs search.
    struct Link { size_t approach,station; };
    const auto bucket=[](Vector2 p){return Key{int(std::floor(p.x/8)),int(std::floor(p.y/8))};};
    std::multimap<Key,Link> traces;
    for(size_t a=0;a<approaches.size();++a) {
        const auto& line=approaches[a].steps;
        for(size_t j=0;j<line.size();++j) traces.emplace(bucket(line[j].p),Link{a,j});
    }
    for(size_t a=0;a<approaches.size();++a) {
        auto& left=approaches[a];
        if(left.joined) continue;
        auto& line=left.steps;
        for(size_t i=1;i<line.size() && !left.joined;++i) {
            const auto p=line[i].p,dir=direction(line[i-1].p,p);
            const auto [x,y]=bucket(p);
            for(int u=x-1;u<=x+1 && !left.joined;++u) for(int v=y-1;v<=y+1 && !left.joined;++v) {
                auto [it,end]=traces.equal_range({u,v});
                for(;it!=end;++it) {
                    const auto [b,j]=it->second;
                    auto& right=approaches[b];
                    if(b<=a || right.joined || left.rail!=right.rail || !j) continue;
                    auto& back=right.steps;
                    auto d=direction(back[j].p,back[j-1].p);
                    auto delta=Vector2Subtract(p,back[j].p);
                    float overlap=Vector2DotProduct(delta,dir);
                    if(Vector2DotProduct(dir,d)<.95f || overlap<-.05f || overlap>6.1f ||
                       std::abs(dir.x*delta.y-dir.y*delta.x)>.8f) continue;
                    const float length=line[i].run+back[j].run-overlap;
                    const float rise=back.front().z-line.front().z;
                    if(length<2 || std::abs(rise)>length*(left.rail?.039f:.119f)) continue;
                    // Cut the shared segment once. Recompute chainage after
                    // joining so no grade discontinuity appears on a curve.
                    std::vector<Station> joined(line.begin(),line.begin()+i);
                    for(size_t k=j;k-->0;) {
                        auto station=back[k];
                        float step=Vector2Distance(joined.back().p,station.p);
                        if(step<.05f) continue;
                        station.run=joined.back().run+step;
                        joined.push_back(station);
                    }
                    if(std::abs(rise)>joined.back().run*(left.rail?.04f:.12f)) continue;
                    for(size_t k=0;k<joined.size();++k) {
                        auto& step=joined[k];
                        step.z=line.front().z+rise*step.run/joined.back().run;
                    }
                    line.swap(joined);
                    left.joined=right.joined=true;
                    back.clear();
                    break;
                }
            }
        }
    }
    // Detect valleys in the original DEM before fitting the road mesh.
    // Replace a genuine double ramp with a short deck, not a second road
    // over a hillside. Never bridge a gap in map data or an at-grade gate.
    std::set<Key> occupied;
    if(!roadGrade->dips.empty() || (nativeTerrain && !nativeTerrain->grade.dips.empty()))
        for(const auto& item:approaches) for(const auto& step:item.steps) occupied.insert(bucket(step.p));
    const auto spanDip=[&](Vector2 seed,const terrain::RoadGrade::Dip& dip) {
        if(occupied.contains(bucket(seed))) return;
        float width=0;
        auto start=advance(seed,dip.axis,dip.rail,&width);
        if(!start || wet(*start)!=false) return;
        const float base=height(*start);
        std::vector<Station> line;
        for(float sign:{-1.f,1.f}) {
            auto d=Vector2Scale(dip.axis,sign),p=*start;
            float run=0;
            while(run<dip.run) {
                auto q=advance(p,d,dip.rail,nullptr,true);
                if(!q || wet(*q)!=false || wet(Vector2Lerp(p,*q,.5f))!=false ||
                   occupied.contains(bucket(*q))) return;
                d=direction(p,*q);
                if(sign*Vector2DotProduct(dip.axis,d)<.75f) return;
                const float ground=height(*q);
                run+=Vector2Distance(p,*q);
                line.push_back({*q,ground,ground,sign*run,ground});
                p=*q;
            }
            if(line.back().ground<base+.9f) return;
            if(sign<0) {
                std::ranges::reverse(line);
                line.push_back({*start,base,base,0,base});
            }
        }
        // The fine road mesh has its own wearing course. Do not start
        // its deck below ground just because one shoulder falls away.
        const auto toe=[&](const Station& a,const Station& b) {
            if(!dip.rail && terrainLod==0) return a.ground+roads::lift;
            const auto d=direction(a.p,b.p);
            const auto delta=Vector2Scale({-d.y,d.x},width*.5f);
            return std::min({a.ground,height(Vector2Add(a.p,delta)),height(Vector2Subtract(a.p,delta))})-.04f;
        };
        const float za=toe(line.front(),line[1]),zb=toe(line.back(),line[line.size()-2]);
        const float grade=(zb-za)/(line.back().run-line.front().run);
        if(std::abs(grade)>(dip.rail?.039f:.119f)) return;
        for(size_t i=0;i<line.size();++i) {
            auto& step=line[i];
            step.z=za+grade*(step.run-line.front().run);
            if(step.run==0 && step.z<base+.8f) return;
        }
        for(const auto& step:line) occupied.insert(bucket(step.p));
        approaches.push_back({width,.65f,dip.rail,true,true,std::move(line)});
    };
    if(nativeTerrain) for(const auto& dip:nativeTerrain->grade.dips) {
        const auto p=nativeTerrain->vertices[dip.index].position;
        spanDip({p.x/unitsPerMeter,p.y/unitsPerMeter},dip);
    }
    const auto offset=[&](int i) {
        const int a=std::clamp(i,-innerCells,innerCells);
        const int b=std::clamp(i-a,-middleCells,middleCells);
        return a*terrainSpacing+b*outerSpacing+(i-a-b)*horizonSpacing;
    };
    for(const auto& dip:roadGrade->dips) {
        const float x=gridCenter.x+offset(dip.index%(terrainCells+1)-terrainCells/2);
        const float y=gridCenter.y+offset(dip.index/(terrainCells+1)-terrainCells/2);
        if(nativeTerrain && nativeTerrain->surface(x,y)) continue;
        spanDip({x/unitsPerMeter,y/unitsPerMeter},dip);
    }
    roads::RampSurvey survey;
    const Vector2 centre{observer.x/unitsPerMeter,observer.y/unitsPerMeter};
    const float reach=terrainDetail.fine_m()+64;
    if(terrainLod==0 && !approaches.empty()) for(const auto& map:mapWindow) if(map && map->roads)
        railway::mappedWays(*map,terrainFrame(),centre,reach,false,
            [&](Vector2 a,Vector2 b,bool,bool,unsigned,unsigned flags) {
                if(!(flags&512)) survey.add(a,b,.5f*(flags&255));
            });
    const auto firstApproach=panels.size();
    for(auto& approach:approaches) {
        auto& ramp=approach.steps;
        if(ramp.size()<2) continue;
        const float width=approach.width,deck=ramp.front().z;
        const float grade=approach.rail?.022f:.055f;
        const bool landed=approach.landed || approach.joined;
        Vector2 p=ramp.front().p;
        float z=deck;
        if(!landed) {
            // A short, connected approach may have enough run for the
            // grade but not for both easements. Spend only the spare
            // length on easing rather than losing the entire ramp.
            while(ramp.size()>1 && deck-grade*ramp.back().run>ramp.back().low-.04f)
                ramp.pop_back();
            if(ramp.size()<2) continue;
            const float length=ramp.back().run;
            const float drop=std::max(0.f,deck-ramp.back().low+.04f);
            const float ease=std::clamp(length-drop/grade,0.f,std::min(36.f,.5f*length));
            const bridge_layout::DeckDescent descent{length,drop,ease};
            for(auto& step:ramp) step.z=deck-descent.fall(step.run);
        }
        std::vector<bool> open;
        const bool valley=ramp.front().run<0;
        if(!approach.rail && terrainLod==0 && (!approach.joined || valley)) {
            open=survey.fit(ramp,width,approach.girder,valley,height,[&](Vector2 a,Vector2 d) {
                auto q=advance(a,d,false,nullptr,true);
                return q && wet(*q)==false ? q : std::optional<Vector2>{};
            });
            // Keep the crossing, rails and parapets off the at-grade
            // apron. Stop at an exposed ring and spend the remaining
            // descent on the matching road arm, including at a tight T.
            // A valley has two free ends; a river ramp has only one.
            const auto trim=[&](bool reverse) {
                if(reverse) { std::ranges::reverse(ramp); std::reverse(open.begin(),open.end()); }
                float free=0;
                while(ramp.size()>2 && !open.back() && !open[ramp.size()-2]) {
                    const auto& end=ramp.back();
                    const auto& prev=ramp[ramp.size()-2];
                    if(Vector2Distance(centre,end.p)>reach-32) break;
                    const auto axis=direction(prev.p,end.p);
                    const auto side=Vector2Scale(bridge_layout::normal(axis),width*.5f);
                    const float high=std::max({end.ground,height(Vector2Add(end.p,side)),height(Vector2Subtract(end.p,side))});
                    if(end.z>high+.18f && (free>=.85f*width || end.z>high+.75f)) break;
                    free+=Vector2Distance(prev.p,end.p);
                    open.pop_back();
                    ramp.pop_back();
                }
                if(reverse) { std::ranges::reverse(ramp); std::reverse(open.begin(),open.end()); }
            };
            trim(false);
            if(valley) {
                trim(true);
                survey.levelSpan(ramp,width,height,[&](Vector2 a,Vector2 d) {
                    auto q=advance(a,d,false,nullptr,true,2.f);
                    return q && wet(*q)==false ? q : std::optional<Vector2>{};
                });
            }
            p=ramp.front().p;
            z=ramp.front().z;
        }
        const auto first=panels.size();
        float spacing=0;
        for(size_t i=1;i<ramp.size();++i) {
            const auto& step=ramp[i];
            float next=step.z;
            const bool overhead=!open.empty() && (open[i-1] || open[i]);
            panel(width,approach.rail,approach.girder,false,p,step.p,z,next,0,approach.stone && !overhead);
            spacing+=Vector2Distance(p,step.p);
            if(!overhead && !approach.stone && spacing>=36 && next>step.ground+1.6f) {
                auto axis=direction(p,step.p);
                member(bridgePier,step.p,std::atan2(axis.y,axis.x),(step.ground+next-2)*.5f,
                       2.1f,width*.75f,next-step.ground+1.1f);
                spacing=0;
            }
            p=step.p;
            z=next;
        }
        if(panels.size()>first) {
            panels[first].landingA=valley;
            panels.back().landingB=valley || !approach.joined;
        }
    }
    const auto groundTurns=bridge_layout::joinRoads(panels,mapWindow,terrainFrame(),advance,height,wet,
        [&](Vector2 p,Vector2 d,float width,float ground,float top,float girder) {
            const float bottom=ground-1.5f,cap=top-girder;
            member(bridgePier,p,std::atan2(d.y,d.x),.5f*(bottom+cap),2.1f,width*.75f,cap-bottom);
        },[&](Vector2 p){return terrainLod==0 && Vector2Distance(p,centre)<reach-32;});
    // Ground paint follows the map until the deck actually rises clear.
    // Use the finished panels, including joined viaducts and side ramps,
    // never a speculative trace that failed to find a landing.
    bridge_layout::RampCuts cuts;
    for(size_t i=0;i<panels.size();++i) {
        const auto& part=panels[i];
        if(!part.rail && i<firstApproach) continue;
        const auto side=Vector2Scale(bridge_layout::normal(direction(part.a,part.b)),.5f*part.width);
        const auto clearance=[&](Vector2 p,float z) {
            // Track is replaced along the centreline, including the bank
            // ends of the span. Waiting for the uphill shoulder to clear
            // leaves a second pair of rails under shallow approaches.
            if(part.rail) return z+railStripHeight-height(p);
            // Roads still need the full carriageway clear of the terrain.
            return z-.05f-std::max({height(p),height(Vector2Add(p,side)),height(Vector2Subtract(p,side))});
        };
        const float a=clearance(part.a,part.za),b=clearance(part.b,part.zb);
        if(a<=0 && b<=0) continue;
        const auto start=a>0 ? part.a : Vector2Lerp(part.a,part.b,a/(a-b));
        const auto end=b>0 ? part.b : Vector2Lerp(part.a,part.b,a/(a-b));
        const auto mid=Vector2Lerp(start,end,.5f);
        cuts.add(mapWindow,locationAt(meters(mid.x,mid.y,0)),Vector2Scale(Vector2Subtract(end,start),.5f),part.rail);
    }
    rampPaint=cuts.finish(mapWindow);
    using bridge_layout::Strip;
    using bridge_layout::Ring;
    const auto solidCount=panels.size();
    panels.insert(panels.end(),groundTurns.begin(),groundTurns.end());
    if(terrainCancel.stop_requested()) return;
    auto bays=bridge_layout::smoothDecks(panels);
    if(masonrySpans.size()>1) bridge_layout::pairStoneDecks(bays,panels);
    auto edges=bridge_layout::perimeter(bays,panels);
    const bridge_layout::Masonry masonry{bridges[stoneWall],bridges[stoneArch],bridges[pierCard],unitsPerMeter};
    // smoothDecks preserves panel order. Group the finished sweep back
    // into whole crossings before cutting the semicircular openings.
    size_t cursor=0;
    for(const auto& span:masonrySpans) {
        while(cursor<bays.size() && bays[cursor].panel<span.first) ++cursor;
        const auto first=cursor;
        while(cursor<bays.size() && bays[cursor].panel<span.last) ++cursor;
        masonry.span(std::span(bays).subspan(first,cursor-first),span.openings,height);
    }
    const auto deck=[&](Strip s,size_t source) {
        const auto instance=s.pack<Instance>(unitsPerMeter);
        bridges[bridgeDeck].push_back(instance);
        if(!panels[source].stone) bridges[bridgeSlab].push_back(instance);
    };
    const auto guard=[&](Strip s,size_t source) {
        bridges[panels[source].stone ? stoneGuard : bridgeGuard].push_back(s.pack<Instance>(unitsPerMeter));
    };
    bridge_layout::roundTurns(edges,bays,deck,guard,solidCount);
    for(const auto& edge:edges) if(panels[bays[edge.bay].panel].stone && edge.end>edge.begin) {
        if(edge.prev<0) masonry.guardEnd(edge.a,1);
        if(edge.next<0) masonry.guardEnd(edge.b,-1);
    }
    std::vector<Strip> roadDecks;
    std::vector<Ring> landings;
    for(const auto& bay:bays) {
        if(bay.panel>=solidCount) break;
        const auto& part=panels[bay.panel];
        const auto& [a,b]=bay.deck;
        deck(bay.deck,bay.panel);
        // Use the *finished*, quantised road cross-sections, including
        // stone crowns, valley spans and the approaches of side branches.
        if(!part.rail && terrainLod==0) {
            roadDecks.push_back(Strip::unpack(bridges[bridgeDeck].back(),unitsPerMeter));
            const auto& road=roadDecks.back();
            if(part.landingA && bay.start==0) landings.push_back(road.a.reverse());
            if(part.landingB && bay.end==1) landings.push_back(road.b);
        }
        if(part.stone && bay.panel>=firstApproach)
            masonry.bank(Strip::unpack(bridges[bridgeDeck].back(),unitsPerMeter),height);
        for(int side:{0,1}) {
            const float sign=side ? 1.f : -1.f;
            const auto edge=[](const Ring& r,float s){ return r.offset(s*(r.half-bridge_layout::inset)); };
            const auto p=edge(a,sign),q=edge(b,sign);
            const auto mid=Vector2Lerp(p,q,.5f);
            const float angle=std::atan2(q.y-p.y,q.x-p.x),len=Vector2Distance(p,q);
            if(len<.001f) continue;
            const float z=.5f*(a.z+b.z),grade=(b.z-a.z)/len;
            if(!part.stone) member(bridgeSteel,mid,angle,z-.5f*(part.girder+.4f),len+.10f,.43f,part.girder-.4f,grade);
            // Preserve the original truss rhythm even on subdivided bends.
            if(part.truss && !bay.cut[side]) {
                const float rise=part.number%2 ? 3.2f : -3.2f;
                member(bridgeSteel,mid,angle,z+3.7f,len+.03f,.29f,.32f,grade);
                member(bridgeSteel,mid,angle,z+2.1f+.5f*rise*(bay.start+bay.end-1),
                       len,.22f,.40f,grade+rise*(bay.end-bay.start)/len);
                if(bay.start==0) member(bridgeSteel,p,angle,a.z+2.1f,.26f,.26f,3.2f);
            }
            if(part.rail) {
                const auto track=[&](Ring r) {
                    r.p=r.offset(railway::axis*sign);
                    r.half=.05f;
                    r.z+=railStripHeight;
                    return r;
                };
                bridges[bridgeRail].push_back(Strip{track(a),track(b)}.pack<Instance>(unitsPerMeter));
            }
        }
        if(!part.rail && part.width>=7.2f && !bay.cut[0] && !bay.cut[1] && bay.start<.81f && bay.end>.19f) {
            const auto stripe=[&](float t) {
                auto r=a.blend(b,(t-bay.start)/(bay.end-bay.start));
                r.half=.07f;
                r.z+=.02f;
                return r;
            };
            bridges[roadStripe].push_back(Strip{stripe(.19f),stripe(.81f)}.pack<Instance>(unitsPerMeter));
        }
    }
    if(terrainCancel.stop_requested()) return;
    panels.resize(solidCount);
    buildRoads(roadDecks,landings);
    buildLevelCrossings(panels);
    buildRailways(panels);
    buildSigns();
}
