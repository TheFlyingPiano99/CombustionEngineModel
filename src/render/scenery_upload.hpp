#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>
#include <span>
#include <type_traits>
#include <vector>

namespace SimulatorSandbox {

// Give each model its own slice of the host-coherent vertex buffer. Repack
// only on overflow. Comparing with ordinary RAM avoids reading mapped VRAM.
template<class Item,std::size_t Models>
class SceneryUpload {
    static_assert(std::is_trivially_copyable_v<Item>);
    struct Slot {
        std::size_t start=0,capacity=0;
        std::vector<Item> previous;
    };
    std::array<Slot,Models> slots{};
    std::size_t reserved=0,generation=0;
public:
    std::size_t layout(const std::array<std::size_t,Models>& counts) {
        bool grow=false;
        for(std::size_t i=0;i<Models;++i) grow|=counts[i]>slots[i].capacity;
        if(!grow) return reserved;
        ++generation;
        reserved=0;
        for(std::size_t i=0;i<Models;++i) {
            auto& slot=slots[i];
            slot.previous.clear();
            slot.start=reserved;
            slot.capacity=counts[i]+counts[i]/2+16;
            reserved+=slot.capacity;
        }
        return reserved;
    }
    std::size_t revision() const { return generation; }
    std::size_t first(std::size_t i) const { return slots[i].start; }

    // One writer per model. The caller maps once and joins all writers
    // before unmapping. A shorter draw leaves the unused tail inaccessible.
    std::size_t write(std::size_t i,std::span<const Item> items,Item* mapped) {
        auto& slot=slots[i];
        auto& previous=slot.previous;
        const auto valid=previous.size();
        previous.resize(items.size());
        constexpr std::size_t block=128;
        std::size_t copied=0;
        for(std::size_t j=0;j<items.size();j+=block) {
            const auto count=std::min(block,items.size()-j);
            const auto bytes=count*sizeof(Item);
            if(j+count<=valid && !std::memcmp(previous.data()+j,items.data()+j,bytes)) continue;
            std::memcpy(previous.data()+j,items.data()+j,bytes);
            std::memcpy(mapped+slot.start+j,items.data()+j,bytes);
            copied+=count;
        }
        return copied;
    }
};

} // namespace SimulatorSandbox
