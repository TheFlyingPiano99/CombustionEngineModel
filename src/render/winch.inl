// Fleet IDs survive mesh rebuilds. A tree is a fixed point, never a pointer
// into an instance buffer that background terrain streaming can replace.
Winch::End EngineScene::winchEndpoint(Winch::Anchor a) const {
    if(a.kind==Winch::Kind::truck) return fleet[a.id].parked->anchor(a.point);
    if(a.kind==Winch::Kind::boat) {
        const auto p=Vector3Scale(boatPosition(),1.f/unitsPerMeter);
        const auto r=Vector3Transform({a.point.x,a.point.y,a.point.z},boat.attitude());
        const auto cg=Vector3Transform(boat.hull.cg,boat.attitude());
        const auto offset=Vector3Subtract(r,cg);
        const auto spin=Vector3CrossProduct({boat.rollRate,-boat.pitchRate,boat.yaw},offset);
        const auto turn=linearalgebra::rotateZ(boat.heading);
        return {Car::Vec3{p.x,p.y,p.z}+turn*Car::Vec3{r.x,r.y,r.z},
                turn*Car::Vec3{boat.speed+spin.x,boat.sway+spin.y,boat.heaveRate+spin.z}};
    }
    return {a.point,{}};
}

Vector3 EngineScene::winchEnd() const {
    const auto p=winchEndpoint(truck.winch.target).position;
    return meters(p.x,p.y,p.z);
}

std::vector<EngineScene::WinchTarget> EngineScene::winchTargets() const {
    std::vector<WinchTarget> result;
    if(!truck.driving || !truckInFrame() || truck.winch.connected()) return result;
    const auto from=truck.anchor(Winch::fairlead).position;
    const auto add=[&](Winch::Anchor a) {
        const auto p=winchEndpoint(a).position;
        if(truck.winch.reaches(length(p-from))) result.push_back({a,meters(p.x,p.y,p.z)});
    };
    constexpr float u=unitsPerMeter;
    for(const auto& patch:treePatches) {
        const float reach=patch.radius+(Winch::limit+2)*u;
        if(std::hypot(patch.center.x-u*from.x,patch.center.y-u*from.y)>reach) continue;
        for(const auto& tree:std::span(trees).subspan(patch.first,patch.count)) {
            const auto p=tree.positionAngle,s=tree.sizeTint;
            if(foliage::shrub(foliage::speciesOf(int(s.w)))) continue;
            add({Winch::Kind::tree,0,{p.x/u,p.y/u,p.z/u+std::min(.91f,.22f*s.z/u)}});
        }
    }
    for(size_t id=0;id<fleet.size();++id) {
        if(id==activeTruck) continue;
        const auto pos=truckLocal(id);
        if(!pos || std::hypot(pos->x-from.x,pos->y-from.y)>Winch::limit+4) continue;
        const auto& t=*fleet[id].parked;
        const bool flipped=t.tilt().m[8]<.45f;
        for(size_t i=0;i<(flipped ? Winch::eyes.size() : 8u);++i)
            add({Winch::Kind::truck,id,Winch::eyes[i]});
    }
    if(boat.layout && !remoteFlight() && !boat.aboard) {
        add({Winch::Kind::boat,0,{2.32f,0,.75f}});
        for(float side:{-1.f,1.f}) add({Winch::Kind::boat,0,{-1.94f,side*.63f,.47f}});
    }
    return result;
}

bool EngineScene::connectWinch(Winch::Anchor a) {
    // Revalidate last frame's marker, including its object, not just range.
    for(const auto& target:winchTargets()) {
        const auto& b=target.anchor;
        if(a.kind!=b.kind || a.id!=b.id || length(a.point-b.point)>.01f) continue;
        if(!truck.winch.attach(b,truck.anchor(Winch::fairlead).position,winchEndpoint(b).position)) return false;
        barrierCenter.reset();
        if(b.kind==Winch::Kind::boat) boat.tow=workshop::FishingBoat::Tow{{b.point.x,b.point.y,b.point.z},{}};
        return true;
    }
    return false;
}

void EngineScene::disconnectWinch() {
    const auto a=truck.winch.target;
    if(a.kind==Winch::Kind::truck) {
        fleet[a.id].parked->parkInPlace();
        fleet[a.id].mesh.clear();
    }
    if(boat.tow) boat.moor();
    if(truck.winch.connected()) truck.disconnectWinch();
    barrierCenter.reset();
}

void EngineScene::buildCable(Mesh& mesh) const {
    const auto& w=truck.winch;
    const auto source=truck.anchor(Winch::fairlead).position;
    Vector3 p=meters(source.x,source.y,source.z);
    const auto tip=winchEnd();
    constexpr float r=.008f*unitsPerMeter;
    constexpr Vector4 wire{.34f,.32f,.27f,0},gold{.88f,.47f,.12f,0};
    for(int i=1;i<=Winch::links;++i) {
        const auto node=w.origin+w.nodes[i];
        const auto q=i==Winch::links ? tip : meters(node.x,node.y,node.z);
        if(Vector3DistanceSqr(p,q)>r*r) tube(mesh,p,q,r,r,wire,false,6);
        if(i==Winch::links) {
            const auto tail=Vector3Normalize(Vector3Subtract(p,q));
            if(Vector3LengthSqr(tail)>.5f) tube(mesh,q,Vector3Add(q,Vector3Scale(tail,15*r)),4*r,2*r,gold,true,8);
        }
        p=q;
    }
}
