// A 4x4 coverage lattice spans a whole instance, including its edges.
// Each sample stores two bits of density and one of woodland tint. Two
// 24-bit integers fit exactly in the existing pair of instance floats.
void Scene::selectGrass(Vector3 eye,const std::array<Vector4,4>& planes,bool warm) {
    using Tile=world::MapTile;
    if(terrainVertices().empty() || !meshOrigin || meshOrigin->zoom!=world::StreamPolicy{}.localZoom || planetOverview ||
       std::ranges::none_of(mapWindow,[](const auto& t){return bool(t);})) return;
    constexpr float u=unitsPerMeter;
    constexpr int wrap=world::StreamPolicy::horizonSpan*16-1;
    const int baseX=(meshOrigin->x&~wrap)/4,baseY=(meshOrigin->y&~wrap)/4;
    const auto cover=[&](GrassCache& cache,Vector2 uv,float east,float north) -> unsigned {
        const int x=int(std::floor(uv.x)),y=int(std::floor(uv.y));
        const world::TileKey key{13,(baseX+x+8192)%8192,baseY+y};
        cache.cover[Tile::slot(key)]=true;
        const auto& tile=mapWindow[Tile::slot(key)];
        if(!tile || tile->key!=key || tile->cover.empty()) return 0;
        constexpr int n=Tile::side;
        const Vector2 p{(uv.x-x)*n,(uv.y-y)*n};
        const int ix=int(p.x),iy=int(p.y);
        if(renderWorkshop && ((east>hall.aft_m-1 && east<hall.fore_m+1 && std::abs(north)<hall.halfWidth_m+1) ||
            hall.rampFootprint(east,north,1))) return 0;

        // A tensor quadratic B-spline on cell centres, as in landWeights.
        // Interpolate *membership*, never the numeric class identifiers.
        const auto weights=[](float f) {
            return std::array{.5f*(1-f)*(1-f),.5f+f*(1-f),.5f*f*f};
        };
        const auto wx=weights(p.x-ix),wy=weights(p.y-iy);
        float grass=0,forest=0;
        bool wet=false;
        for(int j=0;j<3;++j) for(int i=0;i<3;++i) {
            int tx=ix+i-1,ty=iy+j-1;
            const auto* src=tile.get();
            if(unsigned(tx)>=n || unsigned(ty)>=n) {
                cache.cover[Tile::slot({13,key.x+(tx>=n)-(tx<0),key.y+(ty>=n)-(ty<0)})]=true;
                src=world::mapAt(mapWindow,key,tx,ty);
                if(!src || src->cover.empty()) continue;
            }
            const auto kind=src->cover[ty*n+tx];
            if(kind==Tile::grass) grass+=wx[i]*wy[j];
            if(kind==Tile::trees) forest+=wx[i]*wy[j];
            wet|=kind==Tile::water;
        }
        float densityMask=grass+forest;
        if(wet && densityMask>.2f)
            densityMask*=1-Mud::gravelFraction((world::waterCoverage(mapWindow,*tile,p.x,p.y)-.5f)*63);
        const unsigned density=unsigned(std::clamp((densityMask-.20f)*5.f+.5f,0.f,3.f));
        if(!density || routeAt(*tile,p,.9f)) return 0;
        const int i=p.x>=n/2,j=p.y>=n/2;
        const world::TileKey child{14,2*key.x+i,2*key.y+j};
        cache.detail[Tile::slot(child)]=true;
        const auto& fine=buildingWindow[Tile::slot(child)];
        if(fine && fine->key==child && routeAt(*fine,{2*p.x-n*i,2*p.y-n*j},.9f)) return 0;
        return density|(forest>grass ? 4u : 0u);
    };
    // Sample the rendered triangles, not a second approximation to the DEM.
    const auto sample=[&](float x,float y) {
        const auto* v=&terrainVertices()[6*(int(y)*terrainCells+int(x))];
        const float fx=x-int(x),fy=y-int(y);
        const auto point=[&](int i){return Vector3{v[i].material.x,v[i].material.y,v[i].position.z};};
        auto result=Vector3Add(Vector3Scale(point(0),1-std::max(fx,fy)),
            Vector3Add(Vector3Scale(point(2),std::min(fx,fy)),Vector3Scale(point(fx>fy?1:5),std::abs(fx-fy))));
        const float dx=x-terrainCells/2,dy=y-terrainCells/2;
        if(nativeTerrain && std::abs(dx)<=innerCells && std::abs(dy)<=innerCells)
            result.z=nativeTerrain->surface(gridCenter.x+dx*terrainSpacing,gridCenter.y+dy*terrainSpacing).value_or(result.z);
        return result;
    };
    const float snow=localSnowLine_m()*u;
    // Project the frustum onto the ground plane without assuming a ground
    // height. Pair each lower bound on Z with each upper bound to eliminate
    // Z. Looking straight down (no upper bounds) correctly keeps every row.
    std::array<Vector4,6> horizontalPlanes{};
    int planeCount=0;
    if(!warm) for(const auto& a:planes) {
        if(a.z==0) horizontalPlanes[planeCount++]=a;
        if(a.z>0) for(const auto& b:planes) if(b.z<0) {
            const float t=a.z/(a.z-b.z);
            horizontalPlanes[planeCount++]=Vector4Add(Vector4Scale(a,1-t),Vector4Scale(b,t));
        }
    }
    // The outer ring uses sixteen times fewer instances per square metre.
    // Warm both caches on the terrain worker, including a grid-snap margin.
    for(int layer=0;layer<2;++layer) {
        const bool coarse=layer!=0;
        auto& cache=grassCaches[layer];
        auto& masks=cache.masks;
        constexpr auto unknown=~std::uint64_t{0};
        constexpr int outerSide=704;
        const int cacheSide=coarse ? outerSide : 512;
        const float metres=coarse ? 20.f : 5.f,step=metres*u;
        const float reach=coarse ? (warm ? 6820.f : lastRanges.grassReach()+20) : (warm ? 1250.f : 1070.f);
        const int radius=int(reach/metres);
        const int cx=int(std::floor(eye.x/step)),cy=int(std::floor(eye.y/step));
        if(terrainBack && masks.empty()) continue;
        const int sx=cx-int(cache.origin.x),sy=cy-int(cache.origin.y);
        const int margin=cacheSide/2-radius-1;
        if(!terrainBack && (masks.empty() || std::abs(sx)>margin || std::abs(sy)>margin)) {
            if(warm && !masks.empty() && std::abs(sx)<cacheSide && std::abs(sy)<cacheSide) {
                std::vector<std::uint64_t> next(masks.size(),unknown);
                for(int y=std::max(0,-sy);y<cacheSide-std::max(0,sy);++y)
                    std::copy_n(masks.begin()+(y+sy)*cacheSide+std::max(0,sx),cacheSide-std::abs(sx),
                                next.begin()+y*cacheSide+std::max(0,-sx));
                masks.swap(next);
            } else {
                masks.assign(cacheSide*cacheSide,unknown);
                cache.cover={};
                cache.detail={};
            }
            cache.origin={float(cx),float(cy)};
        }
        // Adjacent patches and successive camera selections reuse the
        // same grid corners. In particular don't invert the native DEM
        // projection five times per visible patch on every 2 m of travel.
        auto& heights=grassHeights[layer];
        const bool cached=terrainBack && !warm;
        const int pitch=cacheSide+1;
        if(cached && (heights.revision!=terrainGeneration || heights.z.empty() ||
                      heights.origin.x!=cache.origin.x || heights.origin.y!=cache.origin.y)) {
            heights.z.assign(pitch*pitch,world::missingElevation);
            heights.revision=terrainGeneration;
            heights.origin=cache.origin;
        }
        std::array<float,outerSide> xs,ys;
        for(int i=0;i<2*radius+2;++i) {
            xs[i]=terrainIndex((cx+i-radius)*step-gridCenter.x);
            ys[i]=terrainIndex((cy+i-radius)*step-gridCenter.y);
        }
        const auto row=[&](int j,int left,int right) {
            if(ys[j]<0 || ys[j+1]>=terrainCells) return;
            const int y=cy+j-radius,my=y-int(cache.origin.y)+cacheSide/2;
            if(my<0 || my>=cacheSide) return;
            const float py=y*step,dy=py+.5f*step-eye.y;
            // Clip the whole row before reading coverage masks or sampling
            // triangle heights. Retain the same guard as the exact 3D test.
            int begin=left,end=right;
            const float slack=(2*metres+.06f*reach)*u;
            for(int k=0;k<planeCount;++k) {
                const auto p=horizontalPlanes[k];
                const float start=p.x*((cx-radius)*step)+p.y*py+p.w+slack;
                const float slope=p.x*step;
                if(start<0 && start+slope*end<0) { end=-1; break; }
                if(start<0) begin=std::max(begin,int(-start/slope));
                else if(start+slope*end<0) end=std::min(end,int(-start/slope)+1);
            }
            for(int i=begin;i<=end;++i) {
                if(xs[i]<0 || xs[i+1]>=terrainCells) continue;
                const int x=cx+i-radius,mx=x-int(cache.origin.x)+cacheSide/2;
                if(mx<0 || mx>=cacheSide) continue;
                auto& bits=masks[my*cacheSide+mx];
                if(!bits || (warm && bits!=unknown) || (terrainBack && bits==unknown)) continue;
                const float px=x*step,dx=px+.5f*step-eye.x;
                const float horizontal=dx*dx+dy*dy;
                if(horizontal>reach*reach*u*u) continue;
                const auto corner=[&](int a,int b) {
                    const int col=mx+a-i,row=my+b-j;
                    if(!cached || col<0 || row<0) return sample(xs[a],ys[b]);
                    auto& z=heights.z[row*pitch+col];
                    if(!std::isfinite(z)) z=sample(xs[a],ys[b]).z;
                    // The worker has already populated the coverage masks.
                    return Vector3{0,0,z};
                };
                const auto a=corner(i,j);
                const float dz=a.z-eye.z;
                const float distance=std::sqrt(horizontal+dz*dz)/u;
                if(!warm) {
                    if(distance>reach || a.z>snow+50*u) continue;
                    const float guard=(2*metres+.06f*distance)*u;
                    if(std::ranges::any_of(planes,[&](Vector4 p){
                        return p.x*px+p.y*py+p.z*a.z+p.w < -guard;
                    })) continue;
                    // Decide once per aligned 20 m group. All sixteen inner
                    // patches use the same test as their outer replacement.
                    const int gx=coarse ? x : (x>>2),gy=coarse ? y : (y>>2);
                    const int left=coarse ? i : i-(x&3),bottom=coarse ? j : j-(y&3);
                    if(left<0 || bottom<0 || xs[left]<0 || ys[bottom]<0) continue;
                    const float z=coarse ? a.z : corner(left,bottom).z;
                    const Vector3 center{(20*gx+10)*u,(20*gy+10)*u,z};
                    const unsigned hash=world::mixBits(unsigned(gx)*73856093u ^ unsigned(gy)*19349663u);
                    const float change=(976.f+(hash&63))*u;
                    if((Vector3DistanceSqr(center,eye)>=change*change)!=coarse) continue;
                }
                const auto b=corner(i+1,j),c=corner(i+1,j+1),d=corner(i,j+1);
                if(bits==unknown) {
                    bits=0;
                    for(int k=0;k<16;++k) {
                        const float s=(k&3)/3.f,t=(k>>2)/3.f;
                        const auto uv=Vector3Lerp(Vector3Lerp(a,b,s),Vector3Lerp(d,c,s),t);
                        bits|=std::uint64_t(cover(cache,{uv.x,uv.y},metres*(x+s),metres*(y+t)))<<(3*k);
                    }
                    if(warm || !bits) continue;
                }
                constexpr auto mask=0xffffffu;
                const Instance patch{{px,py,float(bits&mask),float(bits>>24)},{a.z,b.z,c.z,d.z}};
                const bool uniform=bits==0x6db6db6db6dbULL || bits==0xffffffffffffULL;
                const auto model=coarse ? (uniform ? grassFar : grassFarEdge) :
                                 distance<lastRanges.grassTransition() ? grassClose :
                                 distance<400 || !uniform ? grassTuft : grassCard;
                batches[model].push_back(patch);
            }
        };
        // Claim blocks nearest the live preload eye while warming. Emit
        // visible rows in grid order to keep instance offsets repeatable.
        if(!warm) {
            for(int j=0;j<=2*radius;++j) row(j,0,2*radius);
            continue;
        }
        using namespace world::routes;
        constexpr int strip=32;
        const int strips=2*radius/strip+1;
        const auto centre=[&](size_t i) {
            return XY{(cx-radius+int(i%strips)*strip+strip/2)*metres,
                      (cy-radius+int(i/strips)*strip+strip/2)*metres};
        };
        RouteScheduler jobs(strips*strips,{{eye.x/u,eye.y/u},sceneryFocus.get(),terrainCancel,false,{},{},
            [&](size_t i,const DispatchView& view){return view.visible(centre(i),.707107*strip*metres);}});
        const auto rank=[&](size_t i,XY p) {
            const auto c=centre(i);
            return RoutePriority{tileDistance(p.x,p.y,c.x-strip*metres/2,c.y-strip*metres/2,strip*metres)};
        };
        while(auto i=jobs.claim(rank)) {
            const int first=int(*i/strips)*strip,left=int(*i%strips)*strip;
            for(int j=first;j<first+strip && j<=2*radius;++j) {
                if(terrainCancel.stop_requested()) break;
                row(j,left,std::min(left+strip-1,2*radius));
            }
            jobs.finish(*i);
        }
        if(terrainCancel.stop_requested()) { masks.clear(); return; }
    }
}

void Scene::grassModels(std::array<Mesh,lodCount>& models) {
    // Stratify the full population into the same 4 x 4 regions used
    // by the cards. Width is in metres, not a distance-dependent scale.
    auto& blades=models[grassClose];
    for(unsigned i=0;i<3200;++i) {
        const auto bits=world::mixBits(i+597u);
        const float x=(i%4+float(bits&65535)/65536.f)/4;
        const float y=((i/4)%4+float(bits>>16)/65536.f)/4;
        const float seed=float(world::mixBits(bits)&65535)/65536.f;
        const auto v=[&](float side,float z) {
            return SceneVertex{{x,y,z},{side,.032f,seed},{0,0,0,-12}};
        };
        smoothQuad(blades,v(-1,0),v(1,0),v(.65f,.52f),v(-.65f,.52f));
        blades.insert(blades.end(),{v(-.65f,.52f),v(.65f,.52f),v(0,1)});
    }
    const auto cards=[&](SceneryLod model,int count,float span) {
        for(int y=0;y<count;++y) for(int x=0;x<count;++x) {
            // The shader scatters each tuft independently within its stratum.
            const float seed=float(world::mixBits(y*count+x+173u)&65535)/65536.f;
            const auto v=[&](float side,float z) {
                return SceneVertex{{(x+.5f)/count,(y+.5f)/count,z},{side,span/count,seed},
                                         {float(foliage::assets+model-grassTuft),span,0,-13}};
            };
            smoothQuad(models[model],v(-1,0),v(1,0),v(1,1),v(-1,1));
        }
    };
    cards(grassTuft,4,5);
    cards(grassCard,2,5);
    cards(grassFarEdge,4,20);
    cards(grassFar,2,20);
    static_assert(grassFar-grassTuft+1==PlantAtlas::grasses);
}
