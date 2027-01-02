#pragma once
#include "common/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <span>

namespace SimulatorSandbox {

namespace planar_contact {
// Static oriented box, in metres. The centre line rises by grade metres
// per metre along the unit direction (dx,dy).
struct Barrier {
    float x,y,z,dx,dy,halfLength,halfWidth,halfHeight,grade;
    unsigned vegetation=0; // one-based index in the current terrain snapshot
};

struct Footprint {
    float offset,halfLength,halfWidth; // centre offset along the vehicle axis
};

// Inelastic normal impulse and a small sliding friction impulse bounded
// by the normal impulse. A separating or purely tangential contact is free.
inline void slide(Vector2 n,float& vx,float& vy) {
    const float inward=-(n.x*vx+n.y*vy);
    if(inward<=0) return;
    const float tangent=n.x*vy-n.y*vx;
    const float drag=std::clamp(tangent,-.06f*inward,.06f*inward);
    vx+=inward*n.x+drag*n.y;
    vy+=inward*n.y-drag*n.x;
}

// A normal stop below the CG (bumper, waterline) can trip a vehicle.
// Use the effective mass at that height. Separating, tangential and
// overlap-only contacts must never feed energy back into the tumble.
inline void tip(Vector2 n,float vx,float vy,float arm,float mass,float ix,float iy,
                float& rollRate,float& pitchRate) {
    const float inward=-(n.x*vx+n.y*vy);
    if(inward<=0 || mass<=0) return;
    const float separating=arm*(n.x*pitchRate+n.y*rollRate);
    const float closing=inward-std::max(0.f,separating);
    if(closing<=0) return;
    const float impulse=closing/(1/mass+arm*arm*(n.x*n.x/iy+n.y*n.y/ix));
    rollRate+=impulse*arm*n.y/ix;
    pitchRate+=impulse*arm*n.x/iy;
}

// Only constrain rotation if it drives the contact point farther in.
// The lever is the signed moment arm of the outward normal about the body.
inline void limitTurn(float lever,float separating,float& yaw) {
    if(lever*yaw < -separating) yaw=-separating/lever;
}

struct Contact {
    Vector2 normal{};
    float depth=0;
    unsigned vegetation=0;
};

// Retain the strongest incoming normal impact during substeps. No
// momentum from a tangential slide or from overlap correction at rest.
struct VegetationImpact {
    unsigned vegetation=0;
    float joules=0;
    Vector2 direction{};
    void record(Contact hit,float inward,float mass) {
        if(!hit.vegetation || inward<=0) return;
        const float energy=.5f*mass*inward*inward;
        if(energy>joules) *this={hit.vegetation,energy,Vector2Negate(hit.normal)};
    }
};

// The four separating axes of the two rectangles include the finite ends
// of a railing. Prefer the deepest overlap first: at a panel joint the
// continuous side face must win over the next panel's shallow end cap.
inline Contact deepest(std::span<const Barrier> barriers,Footprint body,
                       Vector2 origin,Vector2 forward,float bottom,float top,const auto& overlaps) {
    const Vector2 centre=Vector2Add(origin,Vector2Scale(forward,body.offset));
    const float c=forward.x,s=forward.y;
    Contact best;
    for(const auto& wall:barriers) {
        const float rx=centre.x-wall.x,ry=centre.y-wall.y;
        const float along=rx*wall.dx+ry*wall.dy;
        const float across=ry*wall.dx-rx*wall.dy;
        const float l=wall.halfLength,w=wall.halfWidth;
        const float z=wall.z+wall.grade*std::clamp(along,-l,l);
        if(bottom>z+wall.halfHeight || top<z-wall.halfHeight) continue;
        const float cosine=std::abs(c*wall.dx+s*wall.dy);
        const float sine=std::abs(s*wall.dx-c*wall.dy);
        Contact hit{{},std::numeric_limits<float>::max()};
        const auto axis=[&](float distance,float radius,float ax,float ay) {
            const float overlap=radius-std::abs(distance);
            if(overlap<=best.depth) return false;
            if(overlap<hit.depth)
                hit={distance<0 ? Vector2{-ax,-ay} : Vector2{ax,ay},overlap};
            return true;
        };
        if(axis(across,w+body.halfLength*sine+body.halfWidth*cosine,-wall.dy,wall.dx) &&
           axis(along,l+body.halfLength*cosine+body.halfWidth*sine,wall.dx,wall.dy) &&
           axis(rx*c+ry*s,body.halfLength+l*cosine+w*sine,c,s) &&
           axis(ry*c-rx*s,body.halfWidth+l*sine+w*cosine,-s,c) && overlaps(wall))
            best={hit.normal,hit.depth,wall.vegetation};
    }
    return best;
}

inline Contact deepest(std::span<const Barrier> barriers,Footprint body,
                       Vector2 origin,Vector2 forward,float bottom,float top) {
    return deepest(barriers,body,origin,forward,bottom,top,[](const Barrier&){return true;});
}

// Vehicle-local normal and the corner with minimum projection on it.
inline Vector2 localNormal(Vector2 n,Vector2 forward) {
    return {Vector2DotProduct(n,forward),n.y*forward.x-n.x*forward.y};
}

// Clip the common contact plane to both footprints. Use the middle of
// the resulting patch, not an arbitrary bumper corner: a straight push
// should not alternate between left and right yaw impulses.
inline Vector2 patchCentre(const Barrier& a,const Barrier& b,Contact hit) {
    const auto n=hit.normal;
    const Vector2 t{-n.y,n.x};
    const auto local=localNormal(n,{a.dx,a.dy});
    const float radius=a.halfLength*std::abs(local.x)+a.halfWidth*std::abs(local.y);
    const Vector2 plane=Vector2Add({a.x,a.y},Vector2Scale(n,hit.depth*.5f-radius));
    float lo=-std::numeric_limits<float>::max(),hi=-lo;
    for(const auto* box:{&a,&b}) {
        const Vector2 forward{box->dx,box->dy};
        const auto p=localNormal({plane.x-box->x,plane.y-box->y},forward);
        const auto d=localNormal(t,forward);
        const auto clip=[&](float x,float dx,float half) {
            if(std::abs(dx)<1e-6f) return;
            const float centre=-x/dx,span=(half+.003f)/std::abs(dx);
            lo=std::max(lo,centre-span);
            hi=std::min(hi,centre+span);
        };
        clip(p.x,d.x,box->halfLength);
        clip(p.y,d.y,box->halfWidth);
    }
    return Vector2Add(plane,Vector2Scale(t,.5f*(lo+hi)));
}

inline float lever(Footprint body,Vector2 n) {
    const float x=body.offset-std::copysign(body.halfLength,n.x);
    const float y=-std::copysign(body.halfWidth,n.y);
    return x*n.y-y*n.x;
}
}

} // namespace SimulatorSandbox
