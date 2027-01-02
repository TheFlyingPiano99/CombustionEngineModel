delivery::District Scene::deliveryDistrict() const {
    auto title=getWorkshopLocation().name;
    auto split=title.find(" / ");
    return {trafficNetwork(),trafficScenery,terrainFrame(),terrainDatum_m(),unsigned(getWorkshopLocationIndex()),
            std::string(title.substr(0,split)),std::string(title.substr(split+3))};
}
void Scene::updateDeliveries(float seconds,Vector3 position) {
    if(!deliveries || deliveries->disabled) return;
    auto& store=*deliveries;
    auto& s=store.state;
    if(store.poll()) { ++ledgerVersion; planDue=0; }
    const auto phase=s.tracked?s.jobs.at(s.tracked).crate:0;
    auto d=deliveryDistrict();
    if(routeJob!=s.tracked || routePhase!=phase || !d.roads || routeRoads.lock()!=d.roads) {
        directions.clear();
        if(routeRoads.lock()!=d.roads) planDue=0;
        routeRoads=d.roads;
    }
    handovers(seconds,d);
    delivery::Vec3 here{position.x/unitsPerMeter,position.y/unitsPerMeter,position.z/unitsPerMeter};
    if(!truck.driving && !boat.aboard && length(here)<.01f) here.z=NAN;
    if(!directions.empty()) {
        auto first=d.local(directions.front());
        if(std::isfinite(here.z) && (std::abs(first.z-here.z)>3 || length(first-here)>30)) {
            directions.clear();
            planDue=0;
        }
    }
    if(planning.valid() && planning.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
        auto plan=planning.get();
        if(plan.revision==ledgerVersion && d.same(plan.district) && !store.busy()) {
            if(delivery::currentRoute(plan,s,here)) {
                directions=std::move(plan.line);
                routeJob=s.tracked;
                routePhase=phase;
            }
            // Sample only the current published pavement on the scene thread.
            if(delivery::filterNotices(plan,s,[&](delivery::Vec3 p)->std::optional<float> {
                if(!mappedCoverage(p.x,p.y)) return {};
                auto g=truckSurface(p.x,p.y,p.z+.9f);
                if(g.blocked || g.waterDepth>.02f) return {};
                return g.height;
            })) store.commit(std::move(plan.next));
        }
    }
    planDue-=seconds;
    if(planDue>0 || !d.roads || planning.valid() || store.busy() || !catalogue) return;
    const bool offer=!remoteFlight() && !offshoreFrame() &&
        std::ranges::count_if(s.jobs,[&](auto& pair){return pair.second.hangar==d.hangar;})<delivery::slots;
    planDue=s.tracked?.6f:4.f;
    if(!offer && !s.tracked) return;
    delivery::Planning request{std::move(d),s,ledgerVersion,s.tracked,phase,here};
    if(offer) for(auto maps:{&buildingWindow,&mapWindow}) for(auto& tile:*maps)
        if(tile && tile->routeBytes) request.charts.push_back(tile);
    planning=std::async(std::launch::async,[book=catalogue,offer,p=std::move(request)]() mutable {
        p.run(*book,offer);
        return std::move(p);
    });
}

std::vector<delivery::Deck> Scene::cargoDecks(bool presentation) const {
    using namespace linearalgebra;
    std::vector<delivery::Deck> result;
    for(size_t id=0;id<fleet.size();++id) {
        auto p=truckLocal(id);
        auto& t=truckAt(id);
        if(!p || !t.hasBed()) continue;
        auto a=t.anchor({});
        a.position.x=p->x; a.position.y=p->y;
        auto turn=rotateZ(t.heading);
        result.push_back({carrierId(false,id),{a.position,a.velocity,turn*Vec3{t.body.rollRate,-t.body.pitchRate,t.yaw},
            turn*rotateY(-t.body.pitch)*rotateX(t.body.roll)},delivery::truckBed()});
    }
    for(size_t id=0;id<launches.size();++id) {
        auto& b=launchAt(id);
        if(launches[id].distant || launches[id].waitingForBerth || !b.layout || remoteFlight()) continue;
        auto a=boatEye(b,{});
        auto turn=rotateZ(b.heading);
        result.push_back({carrierId(true,id),{a.position,a.velocity,turn*Vec3{b.rollRate,-b.pitchRate,b.yaw},
            turn*rotateY(-b.pitch)*rotateX(b.roll)},delivery::launchDeck(),{},{},true});
    }
    for(auto& [id,bed]:trailers) if((!remoteFlight() && !sailingFrame) ||
            (bed.tractor && *bed.tractor==activeTruck && truckInFrame()))
        result.push_back({id,bed.frame(),Flatbed::boards});
    if(trainWorker) {
        if(presentation) {
            if(auto frame=trainWorker->frame(railRevision))
                result.insert(result.end(),frame->decks.begin(),frame->decks.end());
        } else if(auto state=trainWorker->control();state && state->revision==railRevision)
            result.insert(result.end(),state->decks.begin(),state->decks.end());
    }
    return result;
}

void Scene::releaseCrate(delivery::Id id) {
    auto release=[&](Hook owner) {
        auto& target=drumFor(owner).target;
        if(target.kind==Kind::crate && target.id==id) releaseLine(owner);
    };
    for(size_t i=0;i<fleet.size();++i) {
        auto& crane=truckAt(i).crane;
        if(crane.target.kind==Kind::crate && crane.target.id==id) crane.release();
        release({Kind::truck,i});
    }
    for(size_t i=0;i<launches.size();++i) release({Kind::boat,i});
}

void Scene::handovers(float seconds,const delivery::District& district) {
    auto& store=*deliveries;
    auto& s=store.state;
    auto ids=s.papers();
    auto nearby=[&](delivery::Vec3 p) {
        if(length(p)<4500) return true;
        if(!truck.driving && !boat.aboard) return false;
        auto at=Vector3Scale(boat.aboard?boatPosition():truckPosition(),1.f/unitsPerMeter);
        return length(p-delivery::Vec3{at.x,at.y,at.z})<4500;
    };
    bedFull=bedMissing=false;
    const auto collecting=truck.hasBed()?occupiedCarrier():0;
    if(pickupTruck!=collecting) {
        stationary.clear();
        pickupTruck=collecting;
    }
    std::erase_if(stationary,[&](auto& entry){
        return std::ranges::none_of(ids,[&](auto id){return s.jobs.at(id).attempt==entry.first;});
    });
    std::erase_if(crates,[&](auto& pair) {
        if(pair.first>=practiceFirst) return false;
        for(auto id:ids) if(s.jobs.at(id).crate==pair.first) {
            if(rigWaiting(truck,pair.first,pair.second)) return false;
            auto p=district.local(s.jobs.at(id).cargo.site);
            if(nearby(p) && length(p-pair.second.motion.p)<10 && mappedCoverage(p.x,p.y)) return false;
        }
        releaseCrate(pair.first);
        return true;
    });
    if(ids.empty()) {
        checkpoint=0;
        if(crates.empty()) previousDecks.clear();
        return;
    }
    auto decks=cargoDecks();
    for(auto id:ids) {
        auto& o=s.jobs.at(id);
        auto& stop=s.client(o).home;
        auto site=district.local(stop.site);
        auto& elapsed=stationary[o.attempt];
        const float delta=std::clamp(seconds,0.f,.1f);
        if(o.crate) {
            auto& saved=o.cargo;
            if(!crates.contains(o.crate)) {
                if(delivery::trailer(saved.carrier)) {
                    auto carrier=std::ranges::find(decks,saved.carrier,&delivery::Deck::id);
                    if(carrier!=decks.end())
                        saved.site=district.geographic(carrier->frame.world({saved.local}).p);
                    else if(trailers.contains(saved.carrier) || std::ranges::any_of(berths,[&](auto& berth){
                        return berth && berth->trailers.contains(saved.carrier);
                    })) continue;
                }
                if(delivery::wagon(saved.carrier)) {
                    // A missing model or stale receipt is not a rejected binding.
                    auto state=trainWorker?trainWorker->control():nullptr;
                    if(ENGINE_RAILWAY && (!state || state->revision!=railRevision ||
                       state->accepted!=loadSerial || !loadCarriers.contains(o.crate) ||
                       loadCarriers.at(o.crate)!=saved.carrier)) continue;
                    bool rejected=!ENGINE_RAILWAY || state->rejected.contains(o.crate);
                    auto it=std::ranges::find(decks,saved.carrier,&delivery::Deck::id);
                    if(rejected) {
                        saved.carrier=UINT64_MAX;
                    } else if(it==decks.end()) continue;
                    else {
                        saved.site=district.geographic(it->frame.world({saved.local,{},{},saved.orientation}).p);
                    }
                }
                auto p=district.local(saved.site);
                if(!nearby(p) || !mappedCoverage(p.x,p.y)) continue;
                auto& b=crates[o.crate];
                b.motion={p,{},{},saved.orientation};
                for(auto& d:decks) if(d.id==saved.carrier && (delivery::wagon(d.id) || length(d.frame.p-p)<5)) {
                    b.support=d.id;
                    b.relative={saved.local,{},{},saved.orientation};
                    b.motion=d.frame.world(b.relative);
                    previousDecks[d.id]=d.frame;
                }
                if(!b.support) {
                    auto g=truckSurface(p.x,p.y,p.z);
                    if(saved.carrier) b.motion.p.z=g.height+g.waterDepth+.31f;
                    else b.motion.p.z=std::max(p.z,g.height+.30f);
                    saved.carrier=0;
                }
            }
            auto& b=crates.at(o.crate);
            auto ex=b.motion.q*delivery::Vec3{1,0,0};
            bool ready=!rigWaiting(truck,o.crate,b) && b.grounded && length(b.motion.v)<.1f && length(b.motion.w)<.15f &&
                delivery::inside(site,stop.heading,b.motion.p,.6f,.6f,std::atan2(ex.y,ex.x));
            elapsed=ready?elapsed+delta:0;
            if(elapsed>=.5f && !store.busy()) {
                auto next=s;
                if(next.deliver(id,o.attempt,o.crate)) store.commit(std::move(next));
                return;
            }
        } else {
            const bool parked=truck.driving && truckInFrame() && truck.hasWinch() && truck.parking &&
                std::hypot(truck.speed,truck.sway)<.1f && std::abs(truck.yaw)<.04f &&
                delivery::inside(site,stop.heading,{truck.x+truck.spec().centre*std::cos(truck.heading),
                    truck.y+truck.spec().centre*std::sin(truck.heading),truck.body.z},
                    truck.spec().length,truck.spec().width,truck.heading);
            if(parked && !truck.hasBed()) bedMissing=true;
            elapsed=parked && truck.hasBed()?elapsed+delta:0;
            if(elapsed<.5f || store.busy()) continue;
            for(auto& d:decks) if(d.id==collecting && d.id==occupiedCarrier() && truck.hasBed()) {
                for(float x:{-1.75f,-1.03f,-2.47f}) for(float y:{0.f,-.66f,.66f}) {
                    delivery::Vec3 local{x,y,1.419f};
                    auto pose=d.frame.world({local});
                    if(std::ranges::any_of(crates,[&](auto& pair){
                        auto offset=d.frame.q.conjugate()*(pair.second.motion.p-pose.p);
                        return std::abs(offset.x)<.64f && std::abs(offset.y)<.64f && std::abs(offset.z)<.64f;
                    })) continue;
                    auto next=s;
                    if(next.load(id,o.attempt,{district.geographic(pose.p),d.id,local,{}}))
                        store.commit(std::move(next));
                    return;
                }
                bedFull=true;
            }
        }
    }
    if(crates.empty() || crates.begin()->first>=practiceFirst) checkpoint=0;
    else checkpoint+=seconds;
    if(checkpoint>5 && !store.busy()) {
        checkpoint=0;
        store.commit(s);
    }
}

bool Scene::yardCargoActive() const {
    // Distant stationary practice boxes must not force a short simulation
    // clock on a driver across town. Keep supported and hooked loads awake.
    for(const auto& [id,b]:crates) {
        if(id<practiceFirst) return true;
        if(remoteFlight() || sailingFrame) continue;
        const auto p=b.motion.p;
        if(b.support || !b.grounded || (truck.driving && std::hypot(p.x-truck.x,p.y-truck.y)<35) ||
           std::hypot(p.x-observer.x/unitsPerMeter,p.y-observer.y/unitsPerMeter)<60) return true;
    }
    return false;
}

void Scene::stepCargo(float seconds) {
    if(!(seconds>0) || !yardCargoActive()) return;
    auto decks=cargoDecks();
    // A window can be withdrawn between the input and presentation steps.
    // Leave the last geographic checkpoint intact until coverage returns.
    std::erase_if(crates,[&](auto& entry) {
        if(entry.first>=practiceFirst || rigWaiting(truck,entry.first,entry.second)) return false;
        auto p=entry.second.motion.p;
        auto support=entry.second.support;
        bool hidden=(delivery::wagon(support) || delivery::trailer(support)) && std::ranges::find(decks,support,&delivery::Deck::id)==decks.end();
        if(!hidden && mappedCoverage(p.x,p.y)) return false;
        releaseCrate(entry.first);
        return true;
    });
    if(crates.empty()) return;
    const float dt=std::min(seconds,.065f);
    auto next=decks;
    std::vector<delivery::Motion> initial;
    for(auto& deck:decks) {
        auto prior=previousDecks.find(deck.id);
        auto before=prior==previousDecks.end()?deck.frame:prior->second;
        // A terrain correction changes the reference surface without
        // imparting launch velocity. Preserve displacement relative to it.
        const auto drift=deck.frame.p-before.p-(before.v+deck.frame.v)*(.5f*dt);
        if(std::abs(drift.z)>.04f) before.p.z+=drift.z;
        if(length(drift)>8) before=deck.frame;
        previousDecks[deck.id]=deck.frame;
        initial.push_back(before);
    }
    std::map<delivery::Id,delivery::Surface> surfaces;
    float speed=1;
    for(auto& [id,b]:crates) {
        if(id>=practiceFirst && (remoteFlight() || sailingFrame)) continue;
        if(rigWaiting(truck,id,b)) continue;
        auto p=b.motion.p;
        auto g=truckSurface(p.x,p.y,p.z);
        auto& surface=surfaces[id];
        surface.floor=g.height;
        if(g.waterDepth>0) {
            auto water=boat.water.surface(p.x-boatDatumX(),p.y);
            surface.water=g.height+g.waterDepth+water.height;
            surface.current={water.u,water.v,0};
        }
        speed=std::max(speed,length(b.motion.v)+length(b.motion.w)*.52f);
    }
    const int steps=std::clamp(int(std::ceil(dt*std::max(240.f,speed/.04f))),1,128);
    const float h=dt/steps;
    for(int k=1;k<=steps;++k) {
        for(size_t i=0;i<decks.size();++i)
            decks[i].frame=delivery::interpolate(initial[i],next[i].frame,float(k)/steps);
        for(auto it=crates.begin();it!=crates.end();++it) {
            if(!surfaces.contains(it->first)) continue;
            auto& b=it->second;
            // Keep the loaded body close to the origin throughout the solve.
            // Reconstruct relative displacement independently of map precision.
            auto offset=b.motion.p;
            if(b.support) for(size_t i=0;i<decks.size();++i) if(b.support==decks[i].id) {
                auto before=delivery::interpolate(initial[i],next[i].frame,float(k-1)/steps);
                offset=before.p;
                b.motion.p=before.q*b.relative.p;
                break;
            }
            if(!b.support || std::ranges::none_of(decks,[&](auto& d){return d.id==b.support;})) b.motion.p={};
            for(auto& d:decks) d.frame.p-=offset;
            auto ground=surfaces.at(it->first);
            ground.floor-=offset.z;ground.water-=offset.z;
            b.advance(h,ground,decks);
            b.motion.p+=offset;
            for(size_t i=0;i<decks.size();++i)
                decks[i].frame.p=linearalgebra::lerp(initial[i].p,next[i].frame.p,float(k)/steps);
        }
        for(auto it=crates.begin();it!=crates.end();++it)
            for(auto other=std::next(it);other!=crates.end();++other)
                if(surfaces.contains(it->first) && surfaces.contains(other->first))
                    it->second.collide(other->second);
        if(crates.size()>1) for(auto& [id,b]:crates) if(b.support && surfaces.contains(id))
            for(auto& d:decks) if(b.support==d.id) b.relative=d.frame.local(b.motion);
    }
    for(auto& d:decks) {
        if(delivery::wagon(d.id)) continue; // Railway worker consumes payload mass on its next tick.
        if(delivery::trailer(d.id)) {
            auto& bed=trailers.at(d.id);
            bed.impulse(d.impulse,d.moment-cross(d.frame.q*Flatbed::cg,d.impulse));
            continue;
        }
        auto index=size_t(d.id&((delivery::Id(1)<<47)-1));
        auto apply=[&](auto& vehicle,auto& body,auto& vertical,float mass,delivery::Vec3 inertia,delivery::Vec3 centre) {
            if(mass<=0 || std::min({inertia.x,inertia.y,inertia.z})<=0) return;
            auto inv=linearalgebra::rotateZ(-vehicle.heading);
            auto v=inv*d.impulse*(1/mass);
            auto m=inv*(d.moment-cross(d.frame.q*centre,d.impulse));
            vehicle.speed+=v.x;vehicle.sway+=v.y;vertical+=v.z;
            body.rollRate+=m.x/inertia.x;body.pitchRate-=m.y/inertia.y;vehicle.yaw+=m.z/inertia.z;
        };
        if(d.boat) {
            auto& b=launchAt(index);
            if(!b.adrift && !b.aboard && !b.tow) continue;
            auto& hull=b.hull;
            apply(b,b,b.heaveRate,hull.mass,{hull.rollInertia,hull.pitchInertia,hull.yawInertia},
                {hull.cg.x,hull.cg.y,hull.cg.z});
        } else {
            auto& t=truckAt(index);
            if(!t.driving && !t.coasting && !t.incoming) continue;
            apply(t,t.body,t.body.vz,t.body.mass_kg,t.body.inertia,t.body.cg);
        }
    }
    if(!deliveries || deliveries->disabled || crates.begin()->first>=practiceFirst) return;
    auto district=deliveryDistrict();
    for(auto& [id,o]:deliveries->state.jobs) if(o.crate && crates.contains(o.crate)) {
        auto& b=crates.at(o.crate);
        o.cargo={district.geographic(b.motion.p),b.support,b.relative.p,b.support?b.relative.q:b.motion.q};
    }
}

// One quad per four letters. Keep the stamp clear of the recovery bars
// and just outside the diagonal braces, even on a tilted or carried load.
static void stampCargo(Mesh& mesh,const delivery::Motion& m,const delivery::Resident& to) {
    using linearalgebra::Vec3;
    const auto name=to.name();
    const auto& home=to.home;
    const std::string_view lines[]={name,home.street,home.district,home.city};
    float top=.12f;
    for(auto line:lines) {
        std::vector<unsigned> words;
        for(size_t i=0;i<line.size();) {
            unsigned word=0;
            for(int j=0;j<4 && i<line.size();++j) word|=traffic::nextGlyph(line,i)<<(6*j);
            words.push_back(word);
        }
        words.resize(std::max(size_t(4),words.size()));
        const float width=.44f/float(words.size());
        for(Vec3 n:{Vec3{1,0,0},Vec3{-1,0,0},Vec3{0,1,0},Vec3{0,-1,0}}) {
            const Vec3 right{-n.y,n.x,0},normal=m.q*n;
            const auto origin=n*(n.x==0 ? .302f : .287f);
            float left=-.22f;
            for(auto word:words) {
                auto corner=[&](float x,float z) {
                    auto p=m.p+m.q*(origin+right*(left+x*width)+Vec3{0,0,top+(z-1)*.06f});
                    mesh.push_back({meters(p.x,p.y,p.z),{normal.x,normal.y,normal.z},
                                    {2*x-1,1.6f*z-.7f,0,-6.75f},word});
                };
                corner(0,0);corner(1,0);corner(1,1);
                corner(0,0);corner(1,1);corner(0,1);
                left+=width;
            }
        }
        top-=.06f;
    }
}

void Scene::drawCargo(Mesh& mesh) {
    if(deliveries && !deliveries->disabled) {
        const auto& s=deliveries->state;
        const auto d=deliveryDistrict();
        for(auto& [id,o]:s.jobs) if(o.attempt) {
            const auto& stop=s.client(o).home;
            auto p=d.local(stop.site);
            if(length(p)>750) continue;
            const auto color=o.crate?Vector4{1,.37f,.14f,.22f}:Vector4{.12f,.93f,.62f,.22f};
            auto point=[&](float x,float y) {
                auto v=Vector2Rotate({x,y},stop.heading);
                auto z=truckSurface(p.x+v.x,p.y+v.y,p.z+1).height;
                return meters(p.x+v.x,p.y+v.y,z+.04f);
            };
            for(int i=0;i<9;++i) {
                float x=i-4.5f;
                quad(truckGlass,point(x,-2),point(x+1,-2),point(x+1,2),point(x,2),color);
            }
        }
    }
    if(crates.empty()) return;
    auto frames=cargoDecks(true);
    for(auto& [id,b]:crates) {
        if(id>=practiceFirst && (remoteFlight() || sailingFrame)) continue;
        static const auto& model=fbx::asset("delivery-crate");
        auto m=b.motion;
        if(b.support) for(auto& deck:frames)
            if(deck.id==b.support) m=deck.frame.world(b.relative);
        if(!truckInMeshRange(observer,meters(m.p.x,m.p.y,m.p.z))) continue;
        if(id<practiceFirst && deliveries && !deliveries->disabled) {
            const auto& state=deliveries->state;
            for(const auto& [job,o]:state.jobs) if(o.crate==id) {
                stampCargo(mesh,m,state.client(o));
                break;
            }
        }
        auto q=m.q;
        auto pose=QuaternionToMatrix({q.x,q.y,q.z,q.w});
        for(auto part:{"Slats","Frame","Iron","Eyes"}) for(auto v:model.require(part)) {
            auto p=Vector3Transform(v.position,pose);
            v.position=meters(m.p.x+p.x,m.p.y+p.y,m.p.z+p.z);
            v.normal=Vector3Transform(v.normal,pose);
            mesh.push_back(v);
        }
    }
}
