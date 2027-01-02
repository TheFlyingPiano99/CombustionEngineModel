#pragma once
#include "frame.hpp"
#include <limits>
#include <stdexcept>

namespace SimulatorSandbox::render {
// An upload owns an unpublished destination. Only the submission thread
// issues tickets or compares them with the current slot, after its fence.
struct UploadTicket {
    Resource<MeshId> destination{};
    Resource<MeshId> previous{};

    bool current(uint64_t device,uint64_t origin) const {
        return destination.id.generation && destination.version.device==device &&
               destination.version.origin==origin;
    }
    bool canPublish(uint64_t device,uint64_t origin,Resource<MeshId> live,
                    bool eligible,bool complete) const {
        return eligible && complete && current(device,origin) && live==previous;
    }
};

class UploadIssuer {
    uint64_t device;
    uint32_t next=0;
public:
    explicit UploadIssuer(uint64_t generation):device(generation) {}
    UploadTicket request(uint64_t origin,Resource<MeshId> previous={}) {
        if(next==std::numeric_limits<uint32_t>::max()) throw std::overflow_error("Upload generation exhausted");
        // Even a retried write to a retired spare gets a fresh generation.
        const auto generation=++next;
        const auto slot=previous.id.generation ? previous.id.slot : generation;
        return {{{slot,generation},{device,origin,generation}},previous};
    }
};
}
