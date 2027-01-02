#pragma once
#include <cstdint>
#include <initializer_list>
#include <string>
#include <vector>

namespace SimulatorSandbox::render {
struct Extent {
    uint32_t width,height;
    bool operator==(const Extent&) const=default;
};
enum class Layout { undefined,uploaded,compute,fragment,depth,color,transfer,present };
struct Range {
    uint64_t start=0,count=1; // bytes in buffers, layers in images
};
struct Use {
    enum class Access { read,write,load };
    std::string name;
    Layout layout;
    Access access;
    Extent extent{};
    Range range{};
};
struct Transition {
    std::string pass,resource;
    Range range;
    Layout before,after;
};

// Each plan is local to one frame. Missing optional inputs are explicit
// omissions or imports, never data left over from the previous plan.
class PassPlan {
    struct Region {
        std::string name;
        Extent extent;
        Range range;
        Layout layout;
    };
    std::vector<Region> state;
    std::vector<Transition> barriers;
public:
    void add(const std::string& pass,std::initializer_list<Use> uses);
    const auto& transitions() const { return barriers; }
};

// Offscreen replay draws with the same masks and a transfer readback.
PassPlan receiverPlan(Extent target,Extent viewport,uint64_t maskBytes,bool readback);
}
