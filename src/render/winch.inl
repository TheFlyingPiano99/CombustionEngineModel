// Fleet slots survive changes of driver and streaming. Never keep pointers
// to the selected vehicle or to geometry in a replaceable instance buffer.
Winch::End Scene::boatEye(const Launch& b,Winch::Vec3 point) const {
    const auto p=Vector3Scale(boatPosition(b),1.f/unitsPerMeter);
    const auto r=Vector3Transform({point.x,point.y,point.z},b.attitude());
    const auto offset=Vector3Subtract(r,Vector3Transform(b.hull.cg,b.attitude()));
    const auto spin=Vector3CrossProduct({b.rollRate,-b.pitchRate,b.yaw},offset);
    const auto turn=linearalgebra::rotateZ(b.heading);
    return {Car::Vec3{p.x,p.y,p.z}+turn*Car::Vec3{r.x,r.y,r.z},
            turn*Car::Vec3{b.speed+spin.x,b.sway+spin.y,b.heaveRate+spin.z}};
}

Winch::End Scene::winchEndpoint(Hook a) const {
    if(a.kind==Kind::trailer) return trailers.at(a.id).anchor(a.point);
    if(a.kind==Kind::crate) {
        auto it=crates.find(a.id);
        if(it==crates.end()) return {};
        auto& m=it->second.motion;
        auto arm=m.q*a.point;
        return {m.p+arm,m.velocity(arm)};
    }
    if(a.kind==Kind::truck) return truckAt(a.id).anchor(a.point);
    if(a.kind==Kind::boat) return boatEye(launchAt(a.id),a.point);
    return {a.point,{}};
}

Winch::End Scene::winchSource() const {
    return boat.aboard ? boatEye(boat,workshop::BoatRig::roller) : truck.anchor(Winch::fairlead);
}

Vector3 Scene::winchEnd() const {
    const auto& w=activeWinch();
    const auto p=winchEndpoint(w.target).position+w.trunk.offset;
    return meters(p.x,p.y,p.z);
}

Winch& Scene::drumFor(Hook v) {
    return v.kind==Kind::boat ? launchAt(v.id).rig.winch : truckAt(v.id).winch;
}

std::optional<Winch::Tow>& Scene::inbound(Hook v) {
    return v.kind==Kind::boat ? launchAt(v.id).tow : truckAt(v.id).incoming;
}

bool Scene::trailerInUse(delivery::Id id) const {
    const auto holds=[&](Hook a){return a.kind==Kind::trailer && a.id==id;};
    for(size_t i=0;i<fleet.size();++i)
        if(holds(truckAt(i).winch.target) || holds(truckAt(i).crane.target)) return true;
    for(size_t i=0;i<launches.size();++i)
        if(holds(launchAt(i).rig.winch.target)) return true;
    return false;
}

// Both drums and the crane feed the same moving fittings. The impulse
// acts at the local eye, including its moment about the current centre.
void Scene::applyLineImpulse(Hook a,Winch::Vec3 impulse,float seconds,const Crane* crane) {
    if(a.kind==Kind::trailer) {
        auto& b=trailers.at(a.id);
        b.impulse(impulse,cross(b.frame().q*(a.point-Flatbed::cg),impulse));
    } else if(a.kind==Kind::crate) {
        if(auto it=crates.find(a.id);it!=crates.end()) {
            auto& b=it->second;
            if(crane) crane->applyEye(b,a.point,impulse,seconds);
            else b.push(b.motion.q*a.point,impulse);
        }
    } else if(Winch::vehicle(a.kind) && inbound(a)) {
        if(crane && !crane->attached()) inbound(a).reset();
        else if(seconds>0) inbound(a)->worldForce=impulse*(1/seconds);
    }
}

std::vector<Scene::WinchTarget> Scene::winchTargets(bool crane) const {
    std::vector<WinchTarget> result;
    const auto& w=activeWinch();
    if((!boat.aboard && (!truck.driving || !truck.hasWinch() || !truckInFrame())) || w.connected()) return result;
    if(!boat.aboard && !crane && (!truck.crane.secured || truck.trailer)) return result;
    const auto from=crane?truck.crane.hook.position:winchSource().position;
    const auto add=[&](Hook a) {
        const auto p=winchEndpoint(a).position;
        if(crane ? length(p-from)>std::nextafter(.20f,INFINITY) : !w.reaches(length(p-from))) return;
        auto used=[&](Hook b){return b.kind==a.kind && b.id==a.id && length(b.point-a.point)<.001f;};
        for(size_t i=0;i<fleet.size();++i)
            if(used(truckAt(i).winch.target) || used(truckAt(i).crane.target)) return;
        for(size_t i=0;i<launches.size();++i) if(used(launchAt(i).rig.winch.target)) return;
        if(crane && a.kind!=Kind::tree && a.kind!=Kind::post) {
            const float span=std::hypot(p.x-from.x,p.y-from.y);
            const Vector2 axis=span>1.e-6f?Vector2{(p.x-from.x)/span,(p.y-from.y)/span}:Vector2{1,0};
            if(planar_contact::deepest(barriers,{span*.5f,span*.5f+.012f,.012f},{from.x,from.y},axis,
                    std::min(p.z,from.z)-.012f,std::max(p.z,from.z)+.012f).depth>0) return;
        }
        result.push_back({a,meters(p.x,p.y,p.z)});
    };
    constexpr float u=unitsPerMeter;
    for(const auto& patch:treePatches) {
        const float reach=patch.radius+(Winch::limit+2)*u;
        if(std::hypot(patch.center.x-u*from.x,patch.center.y-u*from.y)>reach) continue;
        for(const auto& tree:std::span(*trees).subspan(patch.first,patch.count)) {
            const auto p=tree.positionAngle,s=tree.sizeTint;
            if(foliage::shrub(foliage::speciesOf(int(s.w)))) continue;
            add({Winch::Kind::tree,0,{p.x/u,p.y/u,p.z/u+std::min(.91f,.22f*s.z/u)}});
        }
    }
    for(const auto& [id,body]:crates) {
        if(id>=practiceFirst && (remoteFlight() || sailingFrame)) continue;
        if(crane) add({Kind::crate,size_t(id),{0,0,.37f}});
        for(float end:{-.32f,.32f}) add({Kind::crate,size_t(id),{end,0,.17f}});
    }
    if(!remoteFlight() && !sailingFrame) {
        for(const auto& [id,b]:trailers) if(!b.tractor && !trailerInUse(id))
            for(float x:{-1.25f,1.25f}) for(float y:{-1.046f,1.046f}) add({Kind::trailer,size_t(id),{x,y,.814f}});
    }
    for(auto p:posts) add({Kind::post,0,p});
    // One two-body tow per hull/chassis. Either end can still have an
    // independent shore line, anchor or mooring. No cyclic tow chains.
    if(boat.aboard ? bool(boat.tow) : bool(truck.incoming)) return result;
    for(size_t id=0;id<fleet.size();++id) {
        if(id==activeTruck && truck.driving) continue;
        const auto pos=truckLocal(id);
        if(!pos || std::hypot(pos->x-from.x,pos->y-from.y)>Winch::limit+4) continue;
        const auto& t=truckAt(id);
        if(t.incoming || t.trailer || !t.crane.secured || Winch::vehicle(t.winch.target.kind)) continue;
        if(t.hasWinch()) {
            const bool flipped=t.tilt().m[8]<.45f;
            for(size_t i=0;i<(flipped ? Winch::eyes.size() : 8u);++i)
                add({Kind::truck,id,Winch::eyes[i]});
        } else {
            for(float end:{-1.f,1.f}) for(float side:{-1.f,1.f})
                add({Kind::truck,id,{t.spec().centre+end*.48f*t.spec().length,side*.34f*t.spec().width,.35f}});
        }
    }
    if(!remoteFlight()) for(size_t id=0;id<launches.size();++id) {
        const auto& b=launchAt(id);
        if(launches[id].distant || launches[id].waitingForBerth || b.aboard || !b.layout || b.tow || Winch::vehicle(b.rig.winch.target.kind)) continue;
        for(auto point:workshop::BoatRig::eyes) add({Kind::boat,id,point});
    }
    return result;
}

std::optional<Winch::Anchor> Scene::pickWinchAnchor(Vector3 eye,Vector3 direction) const {
    const auto ray=Vector3Normalize(direction);
    const auto hit=pickOtherVehicle(eye,ray);
    float range=hit?hit->distance:std::numeric_limits<float>::max();
    std::optional<Hook> choice;
    const auto targets=winchTargets();
    for(const auto& marker:targets) if(marker.anchor.kind==Kind::crate || marker.anchor.kind==Kind::trailer) {
        auto delta=Vector3Subtract(marker.position,eye);
        float depth=Vector3DotProduct(delta,ray);
        if(depth>0 && depth<range && Vector3Length(Vector3CrossProduct(delta,ray))<.39f*unitsPerMeter) {
            range=depth;
            choice=marker.anchor;
        }
    }
    if(choice) return choice;
    if(!hit) return {};
    const auto point=Vector3Add(eye,Vector3Scale(ray,hit->distance));
    const auto kind=hit->target==FlightTarget::boat ? Kind::boat : Kind::truck;
    // Truck and launch slots are independent. Snap only to reachable eyes
    // on the actual hull/chassis hit, never to a neighbouring vehicle.
    std::optional<Hook> closest;
    float best=std::numeric_limits<float>::infinity();
    for(const auto& marker:targets) {
        if(marker.anchor.kind!=kind || marker.anchor.id!=hit->truckId) continue;
        const float d=Vector3DistanceSqr(point,marker.position);
        if(d<best) {
            closest=marker.anchor;
            best=d;
        }
    }
    return closest;
}

bool Scene::connectWinch(Hook a) {
    const Hook owner=boat.aboard ? Hook{Kind::boat,activeLaunch} : Hook{Kind::truck,activeTruck};
    auto& w=drumFor(owner);
    for(const auto& marker:winchTargets()) {
        const auto& b=marker.anchor;
        if(a.kind!=b.kind || a.id!=b.id || length(a.point-b.point)>.01f) continue;
        if(!w.attach(b,winchSource().position,winchEndpoint(b).position)) return false;
        w.stiffnessLimit=boat.aboard || b.kind==Kind::boat || b.kind==Kind::crate || b.kind==Kind::trailer ? 45000.f : 1.6e6f;
        if(Winch::vehicle(b.kind)) inbound(b)=Winch::Tow{owner,b.point};
        if(b.kind==Kind::boat) {
            launchAt(b.id).secured=false;
            launchAt(b.id).adrift=true;
        }
        if(b.kind==Kind::truck) {
            auto& t=truckAt(b.id);
            t.parking=false;
            t.coasting=true;
            fleet[b.id].mesh.clear();
        }
        barrierCenter.reset();
        return true;
    }
    return false;
}

void Scene::releaseLine(Hook source) {
    auto& w=drumFor(source);
    if(source.kind==Kind::truck) {
        auto& c=truckAt(source.id).crane;
        if(Winch::vehicle(c.target.kind)) {inbound(c.target).reset();c.release();}
    }
    if(Winch::vehicle(w.target.kind)) inbound(w.target).reset();
    if(source.kind==Kind::truck) truckAt(source.id).disconnectWinch();
    else w.disconnect();
    barrierCenter.reset();
}

void Scene::disconnectWinch() {
    releaseLine(boat.aboard ? Hook{Kind::boat,activeLaunch} : Hook{Kind::truck,activeTruck});
}

void Scene::finishLine(Winch& w,Hook before) {
    if(!w.connected()) {
        if(Winch::vehicle(before.kind)) inbound(before).reset();
        ++lineBreaks;
        barrierCenter.reset();
    } else if(before.kind==Kind::tree) {
        auto& trunk=w.trunk;
        if(const float energy=trunk.shakeEnergy();energy>0) {
            for(const auto& wall:barriers) {
                if(!wall.vegetation || wall.x!=before.point.x || wall.y!=before.point.y) continue;
                const auto bend=normalize(trunk.offset);
                shakeTree({wall.vegetation,energy,{bend.x,bend.y}});
                break;
            }
        }
    }
}

bool Scene::pairAwake(Hook vehicle,Vector3 eye) {
    const auto visible=[&](Hook v) {
        if(v.kind==Kind::boat) return !launches[v.id].distant && boatInMeshRange(eye,launchAt(v.id));
        const auto p=truckLocal(v.id);
        return p && truckInMeshRange(eye,meters(p->x,p->y,truckAt(v.id).body.z));
    };
    if(!visible(vehicle)) return false;
    const auto& tow=inbound(vehicle);
    const auto other=tow ? tow->source : drumFor(vehicle).target;
    return !Winch::vehicle(other.kind) || visible(other);
}

// The drum always leads the solve, even if the driver has boarded the
// target. Feed its end reaction to the second body on the same short clock.
void Scene::advancePair(Hook vehicle,float seconds,Car::Controls keys,Launch::Controls helm) {
    const auto& tow=inbound(vehicle);
    const auto owner=tow ? tow->source : vehicle;
    const auto target=owner.kind==Kind::truck && truckAt(owner.id).crane.attached() ?
        truckAt(owner.id).crane.target:drumFor(owner).target;
    const bool paired=Winch::vehicle(target.kind);
    const auto step=[&](Hook v,float dt) {
        const bool driver=vehicle.kind==v.kind && vehicle.id==v.id;
        if(v.kind==Kind::boat) stepLaunch(v.id,dt,driver ? helm : Launch::Controls{});
        else stepTruck(v.id,dt,driver ? keys : Car::Controls{});
    };
    if(!paired) return step(owner,seconds);
    for(float left=std::min(seconds,.065f);left>0;) {
        const float dt=std::min(left,.008f);
        step(owner,dt);
        step(target,dt);
        keys.shift=0;
        keys.lamp=keys.range=keys.toggleAssist=keys.park=false;
        helm.pull=helm.lamp=false;
        left-=dt;
    }
}

void Scene::buildWinch(Mesh& mesh,const Winch& w,Winch::Vec3 from) const {
    if(w.connected()) buildCable(mesh,w,from,winchEndpoint(w.target).position+w.trunk.offset);
}

void Scene::buildCable(Mesh& mesh,const Winch& w,Winch::Vec3 source,Winch::Vec3 end,bool rope) const {
    Vector3 p=meters(source.x,source.y,source.z);
    const auto tip=meters(end.x,end.y,end.z);
    constexpr float r=.008f*unitsPerMeter;
    constexpr Vector4 wire{.34f,.32f,.27f,0},gold{.88f,.47f,.12f,0},hemp{.73f,.55f,.29f,0};
    for(int i=1;i<=Winch::links;++i) {
        const auto node=w.origin+w.nodes[i];
        const auto q=i==Winch::links ? tip : meters(node.x,node.y,node.z);
        if(Vector3DistanceSqr(p,q)>r*r) tube(mesh,p,q,r,r,rope ? hemp : wire,false,6);
        if(i==Winch::links) {
            const auto tail=Vector3Normalize(Vector3Subtract(p,q));
            if(Vector3LengthSqr(tail)>.5f) tube(mesh,q,Vector3Add(q,Vector3Scale(tail,15*r)),4*r,2*r,gold,true,8);
        }
        p=q;
    }
}
