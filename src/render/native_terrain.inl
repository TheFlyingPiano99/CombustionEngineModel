// The original mesh still supplies the outer LODs, the map
// coordinates and a fallback for missing tiles. Indices cut a hole in it:
// the native samples are appended to the same vertex buffer, not overlaid.
struct EngineScene::NativeTerrain {
    std::vector<EngineSceneVertex> vertices;
    std::vector<uint32_t> indices,rows;
    // Lowest native or stitch triangle touching each outer mesh cell.
    // Built on the terrain worker, independent of building density.
    std::vector<float> cellFloor;
    int width=0,height=0,padding=0;
    Vector2 origin{},east{},north{};

    terrain::RoadGrade grade;
    std::vector<float> elevations;

    // Invert the local projection, correcting for the scale change within a tile.
    enum class Field { terrain, solid, shore };
    std::optional<float> surface(float x,float y,std::optional<Vector3> focus={},float* slope=nullptr,
                                 Field field=Field::terrain) const {
        const auto coordinates=[&](float dx,float dy) {
            return Vector2{east.x*dx+east.y*dy,north.x*dx+north.y*dy};
        };
        auto q=coordinates(x-origin.x,y-origin.y);
        if(q.x< -16 || q.y< -16 || q.x>width+16 || q.y>height+16) return {};
        const auto plane=[&](Vector2 p) {
            const int i=std::clamp(int(p.x),0,width-2),j=std::clamp(int(p.y),0,height-2);
            const auto* v=vertices.data()+j*width+i;
            const auto at=[&](int k) {
                auto p=v[k].position;
                if(field==Field::solid) p.z=v[k].solidHeight();
                if(field==Field::shore) p.z=float(v[k].shoreCorner());
                return p;
            };
            const auto a=at(0),b=at(1),c=at(width+1),d=at(width);
            const float u=p.x-i,t=p.y-j;
            return Vector3Add(a,Vector3Add(Vector3Scale(Vector3Subtract(c,a),std::min(u,t)),
                Vector3Scale(Vector3Subtract(u>t ? b : d,a),std::abs(u-t))));
        };
        const auto p=plane(q);
        q=Vector2Add(q,coordinates(x-p.x,y-p.y));
        // Round-off at a perimeter sample must not switch contacts back
        // to the smoothed surface.
        constexpr float eps=.001f;
        if(q.x< -eps || q.y< -eps || q.x>width-1+eps || q.y>height-1+eps) return {};
        q.x=std::clamp(q.x,0.f,float(width-1));
        q.y=std::clamp(q.y,0.f,float(height-1));
        if(!focus) return plane(q).z; // grass and water follow the rendered triangles
        const auto terrain=[&](float a,float b){ return interpolated(a,b,focus); };
        const float h=terrain(q.x,q.y);
        return grade.sample(q.x,q.y,h,terrain,slope);
    }

    // Always reconstruct from the original measurements. A corrected
    // shoulder must never become an input tap at the road centre.
    float interpolated(float x,float y,std::optional<Vector3> focus) const {
        const int i=std::min(int(x),width-2),j=std::min(int(y),height-2);
        const auto* v=vertices.data()+j*width+i;
        const auto z=[&](int k) {
            return elevations.empty() ? v[k].position.z : elevations[j*width+i+k];
        };
        const float u=x-i,t=y-j;
        const float h=z(0)+std::abs(u-t)*(z(u>t ? 1 : width)-z(0))+std::min(u,t)*(z(width+1)-z(0));
        if(!focus || i<1 || j<1 || i+2>=width || j+2>=height) return h;
        const auto p=Vector3Lerp(v->position,v[1].position,u);
        const auto s=Vector3Lerp(v[width].position,v[width+1].position,u);
        const float r2=Vector3DistanceSqr({std::lerp(p.x,s.x,t),std::lerp(p.y,s.y,t),h},*focus)/
                       (unitsPerMeter*unitsPerMeter);
        if(r2>=120*120) return h;
        // A tensor quadratic through both endpoints. Use only curvature
        // supported on both sides; do not ring around a single bad pixel.
        const auto curve=[](float a,float b,float c,float d,float s) {
            const float p=(a-b)+(c-b),q=(b-c)+(d-c);
            const float k=p*q>0 ? std::copysign(std::min(std::abs(p),std::abs(q)),p) : 0;
            return std::clamp(std::lerp(b,c,s)-.5f*s*(1-s)*k,std::min(b,c),std::max(b,c));
        };
        const auto row=[&](int j) {
            const int a=j*width;
            return curve(z(a-1),z(a),z(a+1),z(a+2),u);
        };
        const float smooth=curve(row(-1),row(0),row(1),row(2),t);
        const float blend=terrain::ElevationBlend::ease(std::clamp((14400-r2)/10800,0.f,1.f));
        return h+blend*std::clamp(smooth-h,-.04f*unitsPerMeter,.04f*unitsPerMeter);
    }
};

std::span<const EngineSceneVertex> EngineScene::nativeVertices() const {
    if(!nativeTerrain) return {};
    return nativeTerrain->vertices;
}

std::span<const uint32_t> EngineScene::terrainIndices() const {
    if(!nativeTerrain) return {};
    return nativeTerrain->indices;
}

void EngineScene::buildNativeTerrain(float radius) {
    constexpr int zoom=world::StreamPolicy{}.localZoom;
    const int side=world::tileSide(zoom);
    constexpr int wrap=world::StreamPolicy::horizonSpan*16;
    // Unwrap around the very same origin as the ground shader. The extra
    // period keeps the raster indices positive on either side of longitude 180.
    const int west=(terrainCenter->x&~(wrap-1))-wrap;
    const int north=(terrainCenter->y&~(wrap-1))-wrap;
    const int mid=terrainCells/2;
    const auto base=[&](int i,int j){return uint32_t(6*(j*terrainCells+i));};
    const auto uv=[&](int x,int y){return terrainMesh[base(mid+x,mid+y)].material;};
    // Include the protected core on both sides of the terrain snap cell.
    const auto bounds=[&](float offset) {
        constexpr float guard=(terrain::Lod::core_m+.5f*terrain::Spline::snap_m)*unitsPerMeter;
        return std::pair{int(std::floor(std::min(-guard,offset-radius)/terrainSpacing)),
                         int(std::ceil(std::max(guard,offset+radius)/terrainSpacing))};
    };
    const auto [xMin,xMax]=bounds(observer.x-gridCenter.x);
    const auto [yMin,yMax]=bounds(observer.y-gridCenter.y);
    const auto sw=uv(xMin,yMin),nw=uv(xMin,yMax),se=uv(xMax,yMin),ne=uv(xMax,yMax);
    const float left=4*std::min(sw.x,nw.x)+wrap,right=4*std::max(se.x,ne.x)+wrap;
    const float top=4*std::min(nw.y,ne.y)+wrap,bottom=4*std::max(sw.y,se.y)+wrap;
    int x0=3*wrap,y0=x0,x1=0,y1=0,n=0;
    for(const auto& [key,tile]:terrainTiles) {
        if(key.zoom!=zoom) continue;
        const int x=(key.x-west+side)%side,y=key.y-north;
        if(x+1<=left || x>=right || y+1<=top || y>=bottom) continue;
        x0=std::min(x0,x); y0=std::min(y0,y);
        x1=std::max(x1,x+1); y1=std::max(y1,y+1);
        n=std::max(n,tile->samplesPerSide);
    }
    if(!n) return;
    // Each Terrarium pixel is one measurement at the cell centre. In
    // particular, adjacent tiles never share or average an edge sample.
    x0=std::max(x0*n,int(std::ceil(left*n-.5f)));
    x1=std::min(x1*n,int(std::ceil(right*n-.5f)));
    y0=std::max(y0*n,int(std::ceil(top*n-.5f)));
    y1=std::min(y1*n,int(std::ceil(bottom*n-.5f)));
    const int w=x1-x0,h=y1-y0;
    if(w<2 || h<2) return;
    auto patch=std::make_shared<NativeTerrain>();
    patch->width=w;
    patch->height=h;
    patch->vertices.resize(size_t(w)*h);
    auto& vertices=patch->vertices;
    const float datum=terrainDatum_m();
    const auto& frame=terrainFrame();
    bool measured=false;
    std::vector<Vector2> atlas(size_t(w)*h);
    std::vector<float> elevations(atlas.size());
    for(int j=0;j<h;++j) {
        if(terrainCancel.stop_requested()) return;
        const int y=y1-1-j;
        for(int x=x0;x<x1;) {
            const world::TileKey key{zoom,(west+x/n+side)%side,north+y/n};
            const auto it=terrainTiles.find(key);
            const auto* tile=it==terrainTiles.end() ? nullptr : it->second.get();
            const world::TileKey parent{zoom-2,key.x/4,key.y/4};
            const auto& map=mapWindow[world::MapTile::slot(parent)];
            const auto project=[&](int col) {
                const auto p=frame.toLocal(world::tileCoordinate(key,(col%n+.5)/n,(y%n+.5)/n));
                return Vector2{p.east_m*unitsPerMeter,p.north_m*unitsPerMeter};
            };
            const int end=std::min(x1,(x/n+1)*n);
            // Amortize geodetic projection over short horizontal runs.
            // No such approximation is made to the elevation channel.
            while(x<end) {
                const int start=x,stop=std::min(end,x+32);
                const auto a=project(start),b=project(stop-1);
                for(;x<stop;++x) {
                    const auto p=Vector2Lerp(a,b,float(x-start)/std::max(1,stop-1-start));
                    const float gx=mid+(p.x-gridCenter.x)/terrainSpacing,gy=mid+(p.y-gridCenter.y)/terrainSpacing;
                    if(gx<=mid-innerCells+1 || gx>=mid+innerCells-1 ||
                       gy<=mid-innerCells+1 || gy>=mid+innerCells-1) return;
                    const float u=((x+.5f)/n-wrap)*.25f,v=((y+.5f)/n-wrap)*.25f;
                    const auto* cell=&terrainMesh[base(int(gx),int(gy))];
                    // The corners of the rectangular stitch lie in the
                    // blended LOD. Retain the normal mesh height there.
                    const float dx=p.x-observer.x,dy=p.y-observer.y;
                    float z=tile && tile->samplesPerSide==n ? tile->at(x%n,y%n) : world::missingElevation;
                    if(world::usableElevation(z)) {
                        // Ocean soundings describe the seabed, not the
                        // water surface. Keep inland depressions intact.
                        if(z<0 && map && map->key==parent && !map->ocean.empty()) {
                            constexpr int dim=world::MapTile::side;
                            if(map->ocean[int((v-std::floor(v))*dim)*dim+int((u-std::floor(u))*dim)]) z=0;
                        }
                        z=(z-datum)*unitsPerMeter;
                        const float dz=z-observer.z;
                        if(dx*dx+dy*dy+dz*dz>radius*radius &&
                           terrain::coreDistance_m((p.x-gridCenter.x)/unitsPerMeter,(p.y-gridCenter.y)/unitsPerMeter,
                                                   dz/unitsPerMeter)>terrain::Lod::core_m) z=world::missingElevation;
                    } else z=world::missingElevation;
                    const float s=gx-int(gx),t=gy-int(gy);
                    const auto coarse=[&] {
                        return cell[0].position.z*(1-std::max(s,t))+cell[2].position.z*std::min(s,t)
                            +cell[s>t ? 1 : 5].position.z*std::abs(s-t);
                    };
                    if(std::isfinite(z)) {
                        measured=true;
                        // The coarse fallback already includes the mouth
                        // grade. A sharper native DEM step must not poke
                        // back through the channel between those knots.
                        const int a=int(gy)*(terrainCells+1)+int(gx);
                        const auto cut=[&](int i){return waterSurface.mouthCut(i);};
                        const float lowering=(1-std::max(s,t))*cut(a)+std::min(s,t)*cut(a+terrainCells+2)+
                                             std::abs(s-t)*cut(a+(s>t ? 1 : terrainCells+1));
                        if(lowering>0) {
                            const float mix=terrain::ElevationBlend::ease(std::min(1.f,lowering/.5f));
                            z=std::min(z,std::lerp(z-lowering*unitsPerMeter,coarse(),mix));
                        }
                    } else z=coarse();
                    // Keep the workshop floor and the apron on the same datum
                    // as the outer mesh. The native DEM never overrides them.
                    if(renderWorkshop) {
                        const float r=std::max(std::abs(p.x),std::abs(p.y))/unitsPerMeter;
                        const float a=terrain::ElevationBlend::ease(std::clamp((r-72.f)/60.f,0.f,1.f));
                        z=std::lerp(hall.yardHeight_m()*unitsPerMeter,z,a);
                    }
                    const int k=j*w+x-x0;
                    // Water uses a second instance of this XY lattice. Do
                    // not feed its elevation into road grades or contacts.
                    bool spill=false;
                    const float plane=waterPlane(gx,gy,nullptr,&spill).value_or(noWaterPlane);
                    elevations[k]=z;
                    atlas[k]={u,v};
                    const float tint=cell[0].material.w*(1-std::max(s,t))+cell[2].material.w*std::min(s,t)
                                     +cell[s>t ? 1 : 5].material.w*std::abs(s-t);
                    vertices[k]={{p.x,p.y,z},{0,0,1},{u,v,plane,tint},uint32_t(spill)};
                }
            }
        }
    }
    if(!measured) return;
    const auto first=vertices.front().position;
    const auto dx=Vector3Scale(Vector3Subtract(vertices[w-1].position,first),1.f/(w-1));
    const auto dy=Vector3Scale(Vector3Subtract(vertices[(h-1)*w].position,first),1.f/(h-1));
    const float det=dx.x*dy.y-dx.y*dy.x;
    if(!(det>0)) return;
    patch->origin={first.x,first.y};
    patch->east={dy.y/det,-dy.x/det};
    patch->north={-dx.y/det,dx.x/det};
    // Resolve the cross-section in the local frame of the native grid.
    std::vector<float> eastAxis(w),northAxis(h);
    for(int i=0;i<w;++i) eastAxis[i]=i*Vector3Length({dx.x,dx.y,0});
    for(int i=0;i<h;++i) northAxis[i]=i*Vector3Length({dy.x,dy.y,0});
    auto& grade=patch->grade;
    grade.build(mapWindow,*terrainCenter,atlas,eastAxis,[&](int i) {
        const auto p=vertices[i].position;
        return renderWorkshop && std::max(std::abs(p.x),std::abs(p.y))<40*unitsPerMeter;
    },northAxis,unitsPerMeter);
    if(terrainCancel.stop_requested()) return;
    grade.findValleys(elevations,limitRoadSlope);
    if(grade.active()) {
        patch->elevations=std::move(elevations);
        const auto read=[&](float x,float y){return patch->interpolated(x,y,observer);};
        for(int i=0;i<w*h;++i) {
            if((i&4095)==0 && terrainCancel.stop_requested()) return;
            vertices[i].position.z=grade.sample(i%w,i/w,patch->elevations[i],read);
        }
    }
    world::BedCache bedCache;
    BedLattice bed(w,h);
    for(int i=0;i<w*h;++i) {
        if((i&4095)==0 && terrainCancel.stop_requested()) return;
        auto& v=vertices[i];
        const float detail=shoreDetailAt(v.position);
        bed.set(i,v.position.z,detail>0 ? bedDrop(v.position,atlas[i],bedCache) : std::nullopt,v.part!=0,detail);
    }
    for(int i=0;i<w*h;++i) vertices[i].part=bed.part(i);
    for(int y=0;y<h;++y) for(int x=0;x<w;++x) {
        auto* v=&vertices[y*w+x];
        const auto [left,right,down,upward]=grade.stencil(y*w+x);
        const auto solid=[&](int k) {
            auto p=v[k].position;
            p.z=v[k].solidHeight();
            return p;
        };
        const auto east=Vector3Subtract(solid(right),solid(-left));
        const auto up=Vector3Subtract(solid(upward*w),solid(-down*w));
        v->normal=Vector3Normalize(Vector3CrossProduct(east,up));
    }

    // One indexed draw. Walk the two perimeters in order so the seam
    // references the very same vertices as both grids (no skirts or holes).
    int l=terrainCells,b=l,e=0,t=0;
    for(int k:{0,w-1,(h-1)*w,h*w-1}) {
        const auto p=vertices[k].position;
        const int x=int(terrainIndex(p.x-gridCenter.x)),y=int(terrainIndex(p.y-gridCenter.y));
        l=std::min(l,x-1); e=std::max(e,x+2);
        b=std::min(b,y-1); t=std::max(t,y+2);
    }
    auto& indices=patch->indices;
    indices.reserve(6*(size_t(w)*h+terrainCells*terrainCells));
    const auto fine=[&](int i,int j){return uint32_t(terrainMesh.size()+j*w+i);};
    const auto tri=[&](uint32_t a,uint32_t b,uint32_t c){indices.insert(indices.end(),{a,b,c});};
    patch->cellFloor.assign(terrainCells*terrainCells,std::numeric_limits<float>::infinity());
    const auto record=[&](Vector3 lo,Vector3 hi) {
        // The entire replacement mesh is inside the uniform inner band.
        const int x0=int(mid+(lo.x-gridCenter.x)/terrainSpacing),x1=int(mid+(hi.x-gridCenter.x)/terrainSpacing);
        const int y0=int(mid+(lo.y-gridCenter.y)/terrainSpacing),y1=int(mid+(hi.y-gridCenter.y)/terrainSpacing);
        for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) {
            auto& z=patch->cellFloor[y*terrainCells+x];
            z=std::min(z,lo.z);
        }
    };
    const auto stitch=[&](uint32_t a,uint32_t b,uint32_t c) {
        tri(a,b,c);
        const auto point=[&](uint32_t k) {
            return k<terrainMesh.size() ? terrainMesh[k].position : vertices[k-terrainMesh.size()].position;
        };
        const auto p=point(a),q=point(b),r=point(c);
        record(Vector3Min(Vector3Min(p,q),r),Vector3Max(Vector3Max(p,q),r));
    };
    const auto join=[&](int row,int inner,bool south) {
        int i=l,j=0;
        while(i<e || j<w-1) {
            const auto a=base(i,row),d=fine(j,inner);
            const bool outer=i<e && (j==w-1 || (i+1-l)*(w-1)<=(j+1)*(e-l));
            const auto next=outer ? base(++i,row) : fine(++j,inner);
            if(south) stitch(a,next,d);
            else stitch(a,d,next);
        }
    };
    patch->padding=4+int(std::ceil(std::abs(dy.y)/terrainSpacing));
    int j=0;
    for(int y=0;y<terrainCells;++y) {
        if(terrainCancel.stop_requested()) return;
        patch->rows.push_back(uint32_t(indices.size()));
        const auto original=[&](int start,int end) {
            for(auto k=base(start,y);k<base(end,y);++k) indices.push_back(k);
        };
        if(y<b || y>=t) { original(0,terrainCells); continue; }
        original(0,l);
        original(e,terrainCells);
        if(y==b) join(b,0,true);
        while(j<h-1 && (j+1)*(t-b)<=(y+1-b)*(h-1)) {
            for(int i=0;i<w-1;++i) {
                const auto a=fine(i,j);
                tri(a,a+1,a+w+1);
                tri(a,a+w+1,a+w);
                const auto* v=vertices.data()+j*w+i;
                const auto p=v->position,q=v[1].position,r=v[w].position,s=v[w+1].position;
                record(Vector3Min(Vector3Min(p,q),Vector3Min(r,s)),Vector3Max(Vector3Max(p,q),Vector3Max(r,s)));
            }
            stitch(base(l,y),fine(0,j),fine(0,j+1));
            stitch(base(e,y),fine(w-1,j+1),fine(w-1,j));
            ++j;
        }
        stitch(base(l,y),fine(0,j),base(l,y+1));
        stitch(base(e,y),base(e,y+1),fine(w-1,j));
        if(y+1==t) join(t,h-1,false);
    }
    patch->rows.push_back(uint32_t(indices.size()));
    // Include rotated tile corners in row-clipped camera and shadow passes.
    patch->padding+=int(std::ceil(std::abs(dx.y)*(w-1)/terrainSpacing));
    nativeTerrain=std::move(patch);
}
