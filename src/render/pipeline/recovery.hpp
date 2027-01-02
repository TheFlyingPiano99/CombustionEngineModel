#pragma once
#include "frame.hpp"
#include <stdexcept>

namespace SimulatorSandbox::render {
// An extent can be replaced without retiring device-local mesh tickets.
// Only a completed swapchain may install a new drawable generation.
class Drawable {
    using State=DeviceEvent::State;
    DeviceEvent event;
    int requestedWidth=0,requestedHeight=0;
public:
    explicit Drawable(uint64_t device):event{State::deferred,device,0,0,0} {}
    const DeviceEvent& current() const { return event; }
    bool ready() const { return event.state==State::ready || event.state==State::resized; }
    bool matches(int width,int height) const {
        return ready() && width==requestedWidth && height==requestedHeight;
    }
    DeviceEvent suspend(uint64_t frame) {
        if(event.state==State::lost) return event;
        event={State::deferred,event.device,frame,0,0,event.extentGeneration};
        return event;
    }
    DeviceEvent install(uint64_t frame,int width,int height,uint32_t actualWidth,uint32_t actualHeight) {
        if(event.state==State::lost || width<=0 || height<=0 || !actualWidth || !actualHeight)
            throw std::logic_error("Cannot install an invalid drawable");
        requestedWidth=width;
        requestedHeight=height;
        event={event.extentGeneration ? State::resized : State::ready,event.device,frame,
               actualWidth,actualHeight,event.extentGeneration+1};
        return event;
    }
    DeviceEvent lose(uint64_t frame) {
        event.frame=frame;
        event.state=State::lost;
        return event;
    }
    bool accepts(const RenderFrame& f) const {
        return ready() && f.device==event.device && f.extentGeneration==event.extentGeneration &&
               f.width==event.width && f.height==event.height;
    }
};
}
