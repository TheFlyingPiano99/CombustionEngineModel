#pragma once
#include "render/route_capture.hpp"
#include "world/route_window.hpp"
#include <cfloat>

namespace route_draw {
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

// Use the actual Vulkan clip volume for each light and camera band. The
// sun uses absolute positions, beams and colour use eye-relative positions.
struct ClipVolume {
    struct Plane {Vector3 n;float d;};
    std::array<Plane,6> planes;
    Vector3 origin;

    ClipVolume(const float16& matrix,Vector3 relativeTo={}):origin(relativeTo) {
        const auto& m=matrix.v;
        for(int i=0;i<6;++i) {
            // -w <= x,y <= w and 0 <= z <= w, including reversed Z.
            auto column=[&](int j){return (i==4?0.f:m[j+3])+(i%2?-1.f:1.f)*m[j+i/2];};
            planes[i]={{column(0),column(4),column(8)},column(12)};
        }
    }
    bool intersects(Vector3 low,Vector3 high) const {
        low=Vector3Subtract(low,origin);
        high=Vector3Subtract(high,origin);
        for(auto [n,d]:planes) {
            const Vector3 nearest{n.x<0?low.x:high.x,n.y<0?low.y:high.y,n.z<0?low.z:high.z};
            if(Vector3DotProduct(n,nearest)+d<0) return false;
        }
        return true;
    }
};

// Build bounds on the upload worker, keeping the original face order and
// coverage layer. Consecutive visible blocks still issue one draw.
struct DrawBlocks {
    struct Block {Vector3 low,high;uint32_t end;};
    std::vector<Block> blocks;

    template<class Points> void build(size_t count,uint32_t step,Points points) {
        blocks.reserve((count+step-1)/step);
        for(size_t i=0;i<count;i+=step) {
            const size_t end=std::min(count,i+step);
            Vector3 lo{FLT_MAX,FLT_MAX,FLT_MAX},hi{-FLT_MAX,-FLT_MAX,-FLT_MAX};
            for(size_t j=i;j<end;++j) points(j,[&](Vector3 p){
                lo=Vector3Min(lo,p);
                hi=Vector3Max(hi,p);
            });
            // Cover the shader's low position bits and projection rounding.
            constexpr Vector3 pad{1,1,1};
            blocks.push_back({Vector3Subtract(lo,pad),Vector3Add(hi,pad),uint32_t(end)});
        }
    }
    void visit(const ClipVolume& clip,auto emit) const {
        uint32_t first=0,end=0;
        for(auto& block:blocks) {
            if(!clip.intersects(block.low,block.high)) {
                if(end>first) emit(first,end-first);
                first=block.end;
            }
            end=block.end;
        }
        if(end>first) emit(first,end-first);
    }
};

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
        std::set<world::routes::XY> tiles;
        std::vector<route_inspection::Prism> prisms;
        std::vector<EngineSceneVertex> vertices,details;
        std::vector<uint32_t> indices;
        DrawBlocks pavement,decoration,members;
    };
    std::shared_ptr<Slice> slice;
    size_t vertexCount() const {return slice?slice->vertexCount:source->drawing.vertices.size();}
    size_t detailCount() const {return slice?slice->detailCount:source->details.size();}
    size_t prismCount() const {return slice?slice->prismCount:source->prisms.size();}
    size_t indexCount() const {return slice?slice->indexCount:source->drawing.indices.size();}
    // Keep triangles crossing the disk edge and compact their referenced
    // vertices. Neither the collision drawing nor the F8 snapshot is edited.
    void select(Vector2 eye,float units) {
        slice=std::make_shared<Slice>();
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
        if(source->compactDetails)
            route_inspection::selectDetails(*source,slice->details,eye,reach);
        const auto& d=source->details;
        for(size_t i=0;i+2<d.size();i+=3)
            if(touches(d[i].position,d[i+1].position,d[i+2].position))
                slice->details.insert(slice->details.end(),d.begin()+i,d.begin()+i+3);
        for(const auto& part:source->prisms) {
            const auto& corners=part.corners;
            const auto x=std::ranges::minmax(corners,{},&Vector3::x);
            const auto y=std::ranges::minmax(corners,{},&Vector3::y);
            const float dx=std::clamp(eye.x,x.min.x,x.max.x)-eye.x;
            const float dy=std::clamp(eye.y,y.min.y,y.max.y)-eye.y;
            if(dx*dx+dy*dy<=reach*reach) slice->prisms.push_back(part);
        }
        slice->prismCount=slice->prisms.size();
        slice->vertexCount=slice->vertices.size();
        slice->detailCount=slice->details.size();
        slice->indexCount=slice->indices.size();
        slice->pavement.build(indexCount(),1536,[&](size_t i,auto point){
            point(slice->vertices[slice->indices[i]].position);
        });
        slice->decoration.build(detailCount(),1536,[&](size_t i,auto point){
            point(slice->details[i].position);
        });
        slice->members.build(prismCount(),128,[&](size_t i,auto point){
            for(auto p:slice->prisms[i].corners) point(p);
        });
    }

    size_t indexOffset() const {
        return (vertexCount()+detailCount())*sizeof(EngineSceneVertex);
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
        // Keep only counts, selection centre and occupied tile coordinates.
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
