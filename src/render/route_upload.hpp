#pragma once
#include "render/route_capture.hpp"

namespace route_draw {
// One allocation contains the indexed wearing surface, non-contact
// triangles and the exact index stream addressed by Drawing::contact.
struct Upload {
    using Revision=std::shared_ptr<const route_inspection::Snapshot>;
    Revision source;
    size_t written=0;

    size_t indexOffset() const {
        return (source->drawing.vertices.size()+source->details.size())*sizeof(EngineSceneVertex);
    }
    size_t size() const {return indexOffset()+source->drawing.indices.size()*sizeof(uint32_t);}
    Revision ready() const {return source && written==size() ? source : nullptr;}

    // Map the destination once per frame. The final slice can straddle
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
        append(source->drawing.vertices);
        append(source->details);
        append(source->drawing.indices);
    }
};
}
