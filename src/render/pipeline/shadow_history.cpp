#include "shadow_history.hpp"
#include <algorithm>
#include <stdexcept>

namespace SimulatorSandbox::render {
namespace {
bool cells(float center,float radius,float scale,int32_t& lo,int32_t& hi) {
    const double first=std::floor((double(center)-radius)/scale);
    const double last=std::floor((double(center)+radius)/scale);
    if(!(radius>=0 && first>=INT32_MIN && last<INT32_MAX)) return false;
    lo=int32_t(first);
    hi=int32_t(last);
    return true;
}
}

void ShadowHistory::begin(uint64_t device,uint64_t origin,float cellSize,std::span<const SpatialCaster> casters) {
    if(staged) cancel();
    staged=true;
    dirty.clear();
    pending={device,origin,cellSize};
    compatible=completed.device==device && completed.origin==origin && completed.cellSize==cellSize;
    // Conservative XY cells include all heights. Compare exact ordered
    // contents so moving within a cell also changes its revision.
    if(!(cellSize>0 && std::isfinite(cellSize))) {
        pending.cellSize=0;
        compatible=false;
        return;
    }
    for(const auto& caster:casters) {
        int32_t x0,x1,y0,y1;
        if(!cells(caster.center[0],caster.radius,cellSize,x0,x1) ||
           !cells(caster.center[1],caster.radius,cellSize,y0,y1) ||
           int64_t(x1)-x0>8 || int64_t(y1)-y0>8) {
            // Unknown coverage invalidates both this frame and its successor.
            pending.cellSize=0;
            compatible=false;
            return;
        }
        for(int32_t x=x0;x<=x1;++x)
            for(int32_t y=y0;y<=y1;++y) pending.cells[{x,y}].push_back(caster);
    }
    if(!compatible) return;
    for(const auto& [cell,contents]:pending.cells) {
        const auto old=completed.cells.find(cell);
        if(old==completed.cells.end() || old->second!=contents) dirty.push_back(cell);
    }
    for(const auto& [cell,contents]:completed.cells)
        if(!pending.cells.contains(cell)) dirty.push_back(cell);
}

bool ShadowHistory::stage(ShadowFace face) {
    if(!staged) throw std::logic_error("Shadow history requires a frame");
    int32_t x0,x1,y0,y1;
    const auto& p=face.positionRange;
    if(!face.known || !face.slot.generation || !face.slot.side || !pending.cellSize ||
       !cells(p[0],p[3],pending.cellSize,x0,x1) || !cells(p[1],p[3],pending.cellSize,y0,y1))
        return false;
    const bool match=compatible &&
        std::find(completed.faces.begin(),completed.faces.end(),face)!=completed.faces.end() &&
        std::none_of(dirty.begin(),dirty.end(),[&](Cell cell) {
            return cell.first>=x0 && cell.first<=x1 && cell.second>=y0 && cell.second<=y1;
        });
    pending.faces.push_back(std::move(face));
    return match;
}

void ShadowHistory::discard(ShadowSlot slot) {
    std::erase_if(pending.faces,[&](const ShadowFace& face){return face.slot==slot;});
}

void ShadowHistory::complete() {
    if(!staged) return;
    completed=std::move(pending);
    staged=false;
}

void ShadowHistory::cancel() {
    // An interrupted frame may already have overwritten a previous tile.
    completed={};
    pending={};
    staged=false;
    compatible=false;
}
}
