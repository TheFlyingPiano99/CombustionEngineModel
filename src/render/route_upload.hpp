#pragma once
#include "render/route_capture.hpp"
#include "world/route_window.hpp"

namespace SimulatorSandbox {

namespace route_draw {
// A route upload is shared by the camera, solar cascades and every local
// light. Test each pass in its own clip space, including light-relative
// coordinates and Vulkan's [0,w] depth interval.
struct RouteFrustum {
    Vector3 origin;
    struct Plane { Vector3 normal,absolute; float offset; };
    std::array<Plane,6> planes;

    RouteFrustum(const float16& matrix,Vector4 eye)
        : origin(eye.w<=0 ? Vector3{eye.x,eye.y,eye.z} : Vector3{}) {
        for(int i=0;i<6;++i) {
            // w +/- x, w +/- y, w - z, z. Match the small positive
            // depth bias on pavement, markings and rails in scene.vert.
            const float w=i==5 ? (eye.w==0 ? .002f/65536 : 0.f) : 1.f;
            auto coefficient=[&](int column) {
                return w*matrix.v[column+3]+(i%2 ? 1.f : -1.f)*matrix.v[column+i/2];
            };
            const Vector3 n{coefficient(0),coefficient(4),coefficient(8)};
            planes[i]={n,{std::abs(n.x),std::abs(n.y),std::abs(n.z)},coefficient(12)};
        }
    }

    bool intersects(Vector3 centre,Vector3 half) const {
        const auto p=Vector3Subtract(centre,origin);
        for(const auto& plane:planes)
            if(Vector3DotProduct(plane.normal,p)+plane.offset+
               Vector3DotProduct(plane.absolute,half)<0) return false;
        return true;
    }
};

// Keep the original primitive order. Bound small contiguous groups during
// upload and merge consecutive visible groups back into a single draw.
struct DrawRanges {
    struct Group { Vector3 centre,half; uint32_t end; };
    std::vector<Group> groups;
    struct Span { uint32_t first,end; };
    std::vector<Span> casters;

    // Coalesce in upload order. Shadow views reuse the colour buffer and
    // skip all group tests on an entirely ground-level range.
    void addCaster(uint32_t first,uint32_t count) {
        if(!casters.empty() && casters.back().end==first) casters.back().end+=count;
        else casters.push_back({first,first+count});
    }
    void routeVisible(const RouteFrustum& view,bool shadow,auto draw) const {
        if(!shadow) return visible(view,draw);
        if(casters.empty()) return;
        auto it=casters.begin();
        visible(view,[&](uint32_t first,uint32_t count) {
            const uint32_t limit=first+count;
            while(it!=casters.end() && it->first<limit) {
                const auto start=std::max(first,it->first);
                const auto end=std::min(limit,it->end);
                if(start<end) draw(start,end-start);
                if(it->end>limit) break;
                ++it;
            }
        },casters.front().first,casters.back().end);
    }

    void build(size_t count,size_t stride,auto visit) {
        groups.clear();
        groups.reserve((count+stride-1)/stride);
        for(size_t first=0;first<count;first+=stride) {
            Vector3 lo{INFINITY,INFINITY,INFINITY},hi{-INFINITY,-INFINITY,-INFINITY};
            const auto end=std::min(first+stride,count);
            for(size_t i=first;i<end;++i) visit(i,[&](Vector3 p) {
                lo={std::min(lo.x,p.x),std::min(lo.y,p.y),std::min(lo.z,p.z)};
                hi={std::max(hi.x,p.x),std::max(hi.y,p.y),std::max(hi.z,p.z)};
            });
            // Allow for split-coordinate residuals and transform rounding.
            const auto half=Vector3Scale(Vector3Subtract(hi,lo),.5f);
            groups.push_back({Vector3Add(lo,half),Vector3Add(half,{.1f,.1f,.1f}),uint32_t(end)});
        }
    }

    // A shadow pass can start or end inside a group. Keep the row
    // restriction even if an adjacent group also intersects this frustum.
    void visible(const RouteFrustum& view,auto draw,uint32_t first=0,uint32_t limit=UINT32_MAX) const {
        auto end=first;
        for(const auto& g:groups) {
            if(g.end<=first) continue;
            if(!view.intersects(g.centre,g.half)) {
                if(end>first) draw(first,end-first);
                first=g.end;
            }
            end=std::min(g.end,limit);
            if(end==limit) break;
        }
        if(end>first) draw(first,end-first);
    }
};

// Measure to the closest point of the footprint, including tiles which
// straddle the radial boundary or the camera's far clipping plane.
inline bool inRenderRange(const route_inspection::Snapshot& source,Vector3 eye,Vector3 forward,
                          float farPlane,float units) {
    const double x=source.centre.x*units-eye.x,y=source.centre.y*units-eye.y;
    const double r=source.radius*units,reach=world::routes::uploadRadius*units;
    const bool disk=!source.cell && source.radius>=world::routes::geometryRadius;
    if(disk ? std::hypot(x,y)>reach+r :
        std::hypot(std::max(0.,std::abs(x)-r),std::max(0.,std::abs(y)-r))>reach) return false;
    if(source.top<source.bottom) return true;
    const double extent=r*(disk?std::hypot(forward.x,forward.y):std::abs(forward.x)+std::abs(forward.y));
    const double z=forward.z>=0?source.bottom:source.top;
    return x*forward.x+y*forward.y+(z-eye.z)*forward.z-extent<=farPlane;
}

// Both samples include the live allocation. Test the driver's padded
// allocation size once, before allocating any part of the replacement.
inline bool canUpload(std::uint64_t allocation,std::uint64_t processFree,
                      std::uint64_t deviceUsed,std::uint64_t deviceLimit) {
    return allocation<=processFree && deviceUsed<=deviceLimit && allocation<=deviceLimit-deviceUsed;
}

// Adjacent 16 m refreshes often differ by just a few primitives. Bound
// reserve space by the immutable source, with no overflow near SIZE_MAX.
inline size_t refreshCapacity(size_t used,size_t available) {
    return used>=available ? used : used+std::min(used/8,available-used);
}

// One allocation contains the indexed wearing surface, non-contact
// triangles and the exact index stream addressed by Drawing::contact.
struct Upload {
    using Revision=std::shared_ptr<const route_inspection::Snapshot>;
    Revision source;
    size_t written=0;
    static constexpr float radius=world::routes::uploadRadius;
    struct Slice {
        Vector2 centre;
        size_t vertexCount=0,detailCount=0,indexCount=0,prismCount=0;
        DrawRanges pavement,trim,structures;
        std::set<world::routes::XY> tiles;
        std::vector<route_inspection::Prism> prisms;
        std::vector<SceneVertex> vertices,details;
        std::vector<uint32_t> indices;
    };
    std::shared_ptr<Slice> slice;
    size_t vertexCount() const {return slice?slice->vertexCount:source->drawing.vertices.size();}
    size_t detailCount() const {return slice?slice->detailCount:source->details.size();}
    size_t prismCount() const {return slice?slice->prismCount:source->prisms.size();}
    size_t indexCount() const {return slice?slice->indexCount:source->drawing.indices.size();}
    // A compact snapshot materializes its facets only during selection.
    // Include them in reserve limits without changing the raw copy offsets.
    size_t sourceDetails() const {
        return source->details.size()+(source->compactDetails ? route_inspection::detailVertexCount(*source->product) : 0);
    }
    size_t sourceBytes() const {
        return (source->drawing.vertices.size()+sourceDetails())*sizeof(SceneVertex)+
               source->drawing.indices.size()*sizeof(uint32_t)+source->prisms.size()*sizeof(route_inspection::Prism);
    }
    // Keep triangles crossing the disk edge and compact their referenced
    // vertices. Neither the collision drawing nor the F8 snapshot is edited.
    void select(Vector2 eye,float units,const Slice* previous=nullptr) {
        // A 16 m refresh usually retains nearly all of a district. Avoid
        // repeatedly reallocating and copying tens of MB on the upload worker.
        auto next=std::make_shared<Slice>();
        if(previous) {
            next->vertices.reserve(refreshCapacity(previous->vertexCount,source->drawing.vertices.size()));
            next->indices.reserve(refreshCapacity(previous->indexCount,source->drawing.indices.size()));
            next->details.reserve(refreshCapacity(previous->detailCount,sourceDetails()));
            next->prisms.reserve(refreshCapacity(previous->prismCount,source->prisms.size()));
        }
        slice=std::move(next);
        slice->centre=eye;
        written=0;
        const float reach=radius*units;
        auto touches=[&](Vector3 a,Vector3 b,Vector3 c){
            const auto x=std::minmax({a.x,b.x,c.x}),y=std::minmax({a.y,b.y,c.y});
            const float dx=std::clamp(eye.x,x.first,x.second)-eye.x;
            const float dy=std::clamp(eye.y,y.first,y.second)-eye.y;
            if(source->cell) {
                const double r=source->radius*units;
                if(x.second<source->centre.x*units-r || x.first>source->centre.x*units+r ||
                   y.second<source->centre.y*units-r || y.first>source->centre.y*units+r) return false;
            }
            return dx*dx+dy*dy<=reach*reach;
        };
        const auto& mesh=source->drawing;
        std::vector<uint32_t> remap(mesh.vertices.size(),UINT32_MAX);
        for(size_t i=0;i+2<mesh.indices.size();i+=3) {
            auto point=[&](size_t k){return mesh.vertices[mesh.indices[i+k]].position;};
            if(!touches(point(0),point(1),point(2))) continue;
            if(!source->raisedFaces.empty() && source->raisedFaces[i/3])
                slice->pavement.addCaster(uint32_t(slice->indices.size()),3);
            // Count actual selected faces, including those from a combined
            // district. A partially intersecting disk may select no faces.
            if(source->cell) slice->tiles.insert(source->centre);
            else {
                const auto a=point(0),b=point(1),c=point(2);
                slice->tiles.insert(world::routes::geometryTileCentre({
                    (double(a.x)+b.x+c.x)/(3.*units),(double(a.y)+b.y+c.y)/(3.*units)}));
            }
            for(size_t k=0;k<3;++k) {
                auto id=mesh.indices[i+k];
                if(remap[id]==UINT32_MAX) {
                    remap[id]=uint32_t(slice->vertices.size());
                    slice->vertices.push_back(mesh.vertices[id]);
                }
                slice->indices.push_back(remap[id]);
            }
        }
        if(source->compactDetails) {
            std::vector<uint8_t> casters;
            route_inspection::selectDetails(*source,slice->details,casters,eye,reach);
            for(size_t i=0;i<casters.size();++i)
                if(casters[i]) slice->trim.addCaster(uint32_t(3*i),3);
        }
        const auto& d=source->details;
        for(size_t i=0;i+2<d.size();i+=3) {
            if(!touches(d[i].position,d[i+1].position,d[i+2].position)) continue;
            if(!source->detailCasters.empty() && source->detailCasters[i/3])
                slice->trim.addCaster(uint32_t(slice->details.size()),3);
            slice->details.insert(slice->details.end(),d.begin()+i,d.begin()+i+3);
        }
        for(size_t i=0;i<source->prisms.size();++i) {
            const auto& part=source->prisms[i];
            const auto& corners=part.corners;
            const auto x=std::ranges::minmax(corners,{},&Vector3::x);
            const auto y=std::ranges::minmax(corners,{},&Vector3::y);
            const float dx=std::clamp(eye.x,x.min.x,x.max.x)-eye.x;
            const float dy=std::clamp(eye.y,y.min.y,y.max.y)-eye.y;
            if(dx*dx+dy*dy>reach*reach) continue;
            if(!source->prismCasters.empty() && source->prismCasters[i])
                slice->structures.addCaster(uint32_t(slice->prisms.size()),1);
            slice->prisms.push_back(part);
        }
        slice->prismCount=slice->prisms.size();
        slice->vertexCount=slice->vertices.size();
        slice->detailCount=slice->details.size();
        slice->indexCount=slice->indices.size();
        slice->pavement.build(slice->indexCount,3*256,[&](size_t i,auto add) {
            add(slice->vertices[slice->indices[i]].position);
        });
        slice->trim.build(slice->detailCount,3*256,[&](size_t i,auto add) {
            add(slice->details[i].position);
        });
        slice->structures.build(slice->prismCount,128,[&](size_t i,auto add) {
            for(auto p:slice->prisms[i].corners) add(p);
        });
    }

    size_t indexOffset() const {
        return (vertexCount()+detailCount())*sizeof(SceneVertex);
    }
    size_t prismOffset() const {return indexOffset()+indexCount()*sizeof(uint32_t);}
    size_t size() const {return prismOffset()+prismCount()*sizeof(route_inspection::Prism);}
    Revision ready() const {return source && written==size() ? source : nullptr;}

    // Map the destination once per transfer. The final slice can straddle
    // either boundary. No concatenated CPU staging copy is required.
    void advance(std::span<std::byte> destination) {
        size_t skip=written;
        auto append=[&](const auto& items) {
            auto bytes=std::as_bytes(std::span(items));
            if(skip>=bytes.size()) {skip-=bytes.size();return;}
            bytes=bytes.subspan(skip);
            skip=0;
            const size_t count=std::min(bytes.size(),destination.size());
            std::ranges::copy(bytes.first(count),destination.begin());
            destination=destination.subspan(count);
            written+=count;
        };
        append(slice?slice->vertices:source->drawing.vertices);
        append(slice?slice->details:source->details);
        append(slice?slice->indices:source->drawing.indices);
        append(slice?slice->prisms:source->prisms);
        // Keep the draw bounds and metadata after releasing staging storage.
        if(slice && written==size() && slice.use_count()==1) {
            decltype(slice->vertices){}.swap(slice->vertices);
            decltype(slice->details){}.swap(slice->details);
            decltype(slice->indices){}.swap(slice->indices);
            decltype(slice->prisms){}.swap(slice->prisms);
        }
    }
};

// Merge overlapping sources by tile. Show work on a replacement ahead
// of the older buffer that remains drawable during the handoff.
inline void markTransfer(route_inspection::Inspection& frame,const route_inspection::Snapshot& source,
                         bool claimed) {
    using world::routes::TileState;
    const auto state=claimed?TileState::processing:TileState::waiting;
    for(const auto& [p,indices]:source.geometryTiles)
        frame.uploads[p]=std::max(frame.uploads[p],state);
}
inline void markUploaded(route_inspection::Inspection& frame,const Upload& upload) {
    if(upload.slice && upload.ready()) for(auto p:upload.slice->tiles)
        frame.uploads.try_emplace(p,world::routes::TileState::finished);
}
}

} // namespace SimulatorSandbox
