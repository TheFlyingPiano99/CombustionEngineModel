#pragma once
#include <algorithm>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory_resource>
#include <utility>

namespace SimulatorSandbox {

namespace world::routes {
// The process sample already includes live geometry, retained stages and
// any previously allocated upload. Charge new allocations only. Sample
// again for each sheet and in chunks during sparse factorization.
class SolveMemory final : public std::pmr::memory_resource {
public:
    using Available=std::function<std::size_t()>;
    explicit SolveMemory(Available free={}) : available(std::move(free)) {}
    std::size_t peak() const {return high;}
    std::size_t live() const {return used;}
    void beginSheet() {limit=remaining=0;}
    // Account for the private mesh copy, whose arrays have the same
    // ordinary allocator as the published mesh it can replace.
    struct Reservation {
        SolveMemory& owner;
        std::size_t bytes;
        Reservation(SolveMemory& pool,std::size_t size):owner(pool),bytes(size) {owner.charge(bytes);}
        Reservation(const Reservation&)=delete;
        ~Reservation() {owner.used-=bytes;}
    };
private:
    Available available;
    std::size_t used=0,high=0,remaining=0,limit=0;
    void charge(std::size_t bytes) {
        if(bytes>remaining) {
            const auto free=available?available():std::numeric_limits<std::size_t>::max();
            if(!limit) limit=free;
            if(bytes>free) throw std::bad_alloc();
            remaining=std::min(free,std::max<std::size_t>(bytes,1024*1024));
        }
        if(bytes>limit-used) throw std::bad_alloc();
        remaining-=bytes;
        used+=bytes;
        high=std::max(high,used);
    }
    void* do_allocate(std::size_t bytes,std::size_t alignment) override {
        charge(bytes);
        try {return std::pmr::new_delete_resource()->allocate(bytes,alignment);}
        catch(...) {used-=bytes;throw;}
    }
    void do_deallocate(void* p,std::size_t bytes,std::size_t alignment) override {
        std::pmr::new_delete_resource()->deallocate(p,bytes,alignment);
        used-=bytes;
    }
    bool do_is_equal(const std::pmr::memory_resource& other) const noexcept override {return this==&other;}
};
}

} // namespace SimulatorSandbox
