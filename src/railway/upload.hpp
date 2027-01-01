#pragma once
#include "render/scene_vertex.hpp"
#include <atomic>
#include <array>
#include <memory>
#include <span>
#include <cstring>
#include <vector>

namespace SimulatorSandbox::trains {
using Batch=std::vector<SceneVertex>;
struct Region {
    size_t offset;
    uint32_t count;
};
// Worker-only. A non-null lane copies just the dirty staging ranges.
struct Transfer {
    struct Range {size_t offset,bytes;};
    virtual void copy(size_t slot,std::span<const Range>)=0;
    virtual bool complete(size_t slot) const=0;
    virtual ~Transfer()=default;
};
// The published snapshot and renderer both hold a lease through the last
// consuming fence. Several frames may share the same stationary range.
class Upload;
struct Slice {
    size_t offset;
    uint32_t count;
    std::shared_ptr<const Region> scenery;
    uint64_t generation;
    size_t index;
    std::shared_ptr<const Upload> owner;
    bool ready() const;
};
class Upload: public std::enable_shared_from_this<Upload> {
    friend struct Slice;
    inline static std::atomic<uint64_t> nextGeneration=0;
    std::span<std::byte> mapped;
    Transfer* transfer;
    std::array<std::weak_ptr<const Slice>,3> active;
    struct Static {
        std::weak_ptr<const Batch> source;
        std::weak_ptr<const Region> flight;
    };
    std::array<Static,2> resident;
public:
    static constexpr size_t stride=9u<<20,stationBytes=7u<<20,capacity=3*stride+2*stationBytes;
    std::atomic<uint64_t> bytes=0,dropped=0,reused=0;
    const uint64_t generation=++nextGeneration;
    explicit Upload(std::span<std::byte> region,Transfer* lane=nullptr):mapped(region),transfer(lane) {}
    // Called after the worker joins and the device drains. Snapshots can
    // outlive the device, but must never poll its fences or write its mapping.
    void retire() noexcept {
        mapped={};
        transfer=nullptr;
    }
    std::shared_ptr<const Slice> put(std::span<const SceneVertex> vertices,
                                     std::shared_ptr<const Batch> fixed={}) {
        auto fail=[&]()->std::shared_ptr<const Slice>{++dropped;return {};};
        size_t moving=0;
        while(moving<active.size() && !active[moving].expired()) ++moving;
        if(moving==active.size() || vertices.size_bytes()>stride || mapped.size()<capacity) return fail();
        auto slot=std::make_shared<Slice>(moving*stride,uint32_t(vertices.size()),nullptr,generation,moving,shared_from_this());
        std::array<Transfer::Range,2> changes{};
        size_t dirty=0;
        if(fixed && !fixed->empty()) {
            auto size=fixed->size()*sizeof(SceneVertex);
            if(size>stationBytes) return fail();
            // The immutable CPU batch identity is also the cache key.
            size_t index=resident.size();
            for(size_t i=0;i<resident.size();++i) {
                if(resident[i].source.lock()==fixed) {index=i;break;}
                if(resident[i].flight.expired()) index=i;
            }
            if(index==resident.size()) return fail();
            auto& cache=resident[index];
            size_t offset=active.size()*stride+index*stationBytes;
            if(cache.source.lock()==fixed) reused+=size;
            else {
                std::memcpy(mapped.data()+offset,fixed->data(),size);
                changes[dirty++]={offset,size};
                bytes+=size;
                cache.source=fixed;
            }
            // All readers of a region must share a single control block.
            slot->scenery=cache.flight.lock();
            if(!slot->scenery) {
                slot->scenery=std::make_shared<Region>(offset,uint32_t(fixed->size()));
                cache.flight=slot->scenery;
            }
        }
        if(!vertices.empty()) std::memcpy(mapped.data()+slot->offset,vertices.data(),vertices.size_bytes());
        if(!vertices.empty()) changes[dirty++]={slot->offset,vertices.size_bytes()};
        if(transfer) {
            try { transfer->copy(moving,std::span(changes).first(dirty)); }
            catch(...) {
                // Invalidate the content key but retain any outstanding reader leases.
                for(auto& cache:resident) cache.source.reset();
                throw;
            }
        }
        bytes+=vertices.size_bytes();
        active[moving]=slot;
        return slot;
    }
};
inline bool Slice::ready() const {
    return !owner->mapped.empty() && (!owner->transfer || owner->transfer->complete(index));
}
}
