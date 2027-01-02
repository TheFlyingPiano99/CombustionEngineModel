#include "railway/runtime.hpp"
#include "railway/motion.hpp"
#include "common/paths.hpp"

namespace SimulatorSandbox::trains {
namespace {
double project(const Path& path,const Gate& gate) {
    double best=36,station=-1;
    for(auto& leg:path.legs) {
        auto& e=path.network->edges[leg.edge];
        auto& c=path.network->curves[e.route];
        if(c.source.layer!=gate.layer) continue;
        for(size_t i=1;i<c.stations.size();++i) {
            auto& a=c.stations[i-1];
            auto& b=c.stations[i];
            auto d=b.position-a.position;
            auto p=Vec{gate.x,gate.y,0}-a.position;
            double f=std::clamp((d.x*p.x+d.y*p.y)/std::max(1e-10,d.x*d.x+d.y*d.y),0.,1.);
            double s=std::lerp(a.distance,b.distance,f);
            if(s<std::min(e.from,e.to) || s>std::max(e.from,e.to)) continue;
            auto diff=p-d*f;
            double r=diff.x*diff.x+diff.y*diff.y;
            if(r<best) {best=r;station=leg.start+std::abs(s-e.from);}
        }
    }
    return station;
}
// On a partial revision, find the still-connected interval containing
// the train. Unknown exits cap authority before the junction in either direction.
std::pair<double,double> confirmedRange(const Train& t,std::shared_ptr<const Network> next) {
    auto& path=t.path;
    size_t middle=&path.leg(t.centre)-path.legs.data();
    auto match=[&](size_t i) {
        Path single{path.network};
        single.append(path.legs[i].edge);
        return single.refresh(next);
    };
    auto centre=match(middle);
    if(!centre || !centre->reversible()) return {};
    auto connected=[&](size_t left,size_t right) {
        Path link{next};
        return link.append(left) && link.append(right) && link.reversible();
    };
    size_t lo=middle,hi=middle,first=centre->legs[0].edge,last=first;
    while(lo) {
        auto prev=match(lo-1);
        if(!prev || !connected(prev->legs[0].edge,first)) break;
        --lo;
        first=prev->legs[0].edge;
    }
    while(hi+1<path.legs.size()) {
        auto following=match(hi+1);
        if(!following || !connected(last,following->legs[0].edge)) break;
        ++hi;
        last=following->legs[0].edge;
    }
    return {path.legs[lo].start,hi+1==path.legs.size()?path.metres:path.legs[hi+1].start};
}

// Only publish a complete, ordered binding. An occupied marker belongs to
// its train for the entire return service, even after a later map update.
bool bindStops(Service& service,const Path& path,const std::vector<Site>& sites) {
    if(!service.live) {
        double previous=-1e9;
        for(auto& stop:service.stops) {
            double wanted=stop.fraction*path.metres;
            bool found=false;
            for(int i=0;i<=120 && !found;++i) {
                double s=wanted+(i%2?1:-1)*((i+1)/2);
                if(s-previous<service.length+16 || !platformFits(path,s,service.length)) continue;
                stop.fraction=s/path.metres;
                previous=s;
                found=true;
            }
            if(!found) return false;
        }
        return true;
    }
    auto next=sites.begin();
    for(auto& stop:service.stops) {
        if(!stop.station.empty()) next=std::find_if(next,sites.end(),[&](auto& p){return p.id==stop.station;});
        if(next==sites.end()) return false;
        stop.station=next->id;
        stop.name=next->name;
        stop.fraction=next->s/path.metres;
        ++next;
    }
    return service.fits(path.metres);
}
}

void Simulation::rebase(const Input& in) {
    if(origin && origin->latitude_deg==in.origin.latitude_deg &&
       origin->longitude_deg==in.origin.longitude_deg && origin->height_m==in.origin.height_m &&
       datum==in.datum) return;
    mapStations.reset();
    if(train && origin) {
        const world::LocalFrame before(*origin),after(in.origin);
        // Keep source arc lengths and absolute terrain height. The immutable
        // district may also be read by road traffic, so transform a private copy.
        auto transform=[&](Vec p) {
            auto here=after.toLocal(before.toEcef(world::LocalPosition{float(p.x),float(p.y),0}));
            return Vec{here.east_m,here.north_m,p.z+datum-in.datum};
        };
        auto copy=std::make_shared<Network>(*train->path.network);
        for(auto& line:copy->curves) for(auto& s:line.stations)
            s.position=transform(s.position);
        for(auto& b:train->bodies) if(b.derailed) b.freePose.position=transform(b.freePose.position);
        train->path.network=std::move(copy);
        auto particle=[&](Vector3 v) {
            auto p=transform({v.x,v.y,v.z});
            return Vector3{float(p.x),float(p.y),float(p.z)};
        };
        cloud.rebase(particle);
        for(auto& jet:vents) jet.plume.rebase(particle);
    }
    datum=in.datum;
    origin=in.origin;
}

void Simulation::exhaust(const Input& in,Train::Detail level,double dt) {
    if(level!=Train::Detail::near)
        for(auto& vent:vents) vent.plume.clear();
    if(level==Train::Detail::point) {
        // A brief camera excursion freezes the old parcels. At one stack
        // lifetime the point samples alone cover all surviving emissions.
        if(history.size()>=35) cloud.clear();
        return;
    }
    auto& t=*train;
    auto& boiler=t.boiler;
    size_t i=t.driver;
    int dir=t.service.cars[i].reversed?-1:1;
    for(auto& sample:history) {
        auto p=t.path.at(sample.s+t.service.length*.5-t.service.cars[i].offset);
        auto v=p.position+p.tangent*(dir*t93::stackX)+p.up*t93::stackZ;
        steam.origin={float(v.x),float(v.y),float(v.z)};
        steam.wind={float(sample.wind.x),float(sample.wind.y),float(sample.wind.z)};
        steam.heat=float(sample.fire);
        steam.flow=float(.14+sample.flow+.2*sample.fire);
        steam.velocity=Vector3Scale({float(p.up.x),float(p.up.y),float(p.up.z)},float(2+4*sample.flow));
        cloud.advance(steam,float(sample.dt),true);
    }
    history.clear();
    auto p=t.pose(i);
    auto x=p.tangent*dir,y=cross(p.up,x);
    auto vec=[](Vec v){return Vector3{float(v.x),float(v.y),float(v.z)};};
    auto nozzle=[&](double u,double v,double z){return vec(p.position+x*u+y*v+p.up*z);};
    double phase=dir*(t.bodies[i].spin+t.unseenTravel/spec(Type::tank).radius);
    double beat=.5+.5*std::cos(4*phase);
    double exhaust=boiler.steam*(.76+.48*beat);
    steam.origin=nozzle(t93::stackX,0,t93::stackZ);
    steam.wind=vec(in.wind);
    steam.heat=float(boiler.fire);
    steam.velocity=vec(p.up*(2+4*exhaust));
    steam.flow=float(.14+exhaust+.2*boiler.fire);
    steam.colour=Vector3Lerp({.56f,.54f,.52f},{.97f,.97f,.99f},
        float(std::clamp(.65+exhaust-.5*boiler.fire,0.,1.)));
    cloud.advance(steam,float(dt),level==Train::Detail::far);
    if(level!=Train::Detail::near) return;
    auto emit=[&](int j,Vector3 position,Vec velocity,double flow,float life) {
        auto& vent=vents[j];
        auto& source=vent.source;
        source.origin=position;
        source.wind=steam.wind;
        source.velocity=vec(velocity);
        source.lifetime=life;
        source.flow=float(flow);
        source.width=.043f;
        vent.plume.advance(source,float(dt),true);
    };
    bool drains=t.speed<2.8 && t.throttle>.05 && !t.waiting && !t.emergency;
    int j=0;
    for(int side:{-1,1}) {
        t93::Motion drive(phase,side);
        for(int end:{-1,1})
            emit(j++,nozzle(2.05+end*.36,side*1.164,.387),
                x*(end*3.)+y*(side*2.7)-p.up*.83,
                drive.drain(end,dir*t.direction,boiler.pressure,drains),.44f);
    }
    emit(4,nozzle(-1.615,0,3.728),p.up*6.2,boiler.safety?.83:0,1.35f);
}

void Simulation::protect(const Input& in,Safety& safety,double dt) {
    auto& t=*train;
    const auto& path=t.path;
    t.authority=path.metres;
    if(held) {
        double remaining=t.direction>0?confirmedTo-t.lead():t.lead()-confirmedFrom;
        t.authority=confirmedTo>confirmedFrom?std::max(0.,remaining-5):0;
        safety.message="Waiting for confirmed railway track";
    }
    const double occupied=std::abs(t.lead()-t.tail());
    const double horizon=25+t.speed*(9+t.service.length/230)+t.speed*t.speed/1.1;
    if(sections.empty()) sections=dispatch.blocks(t.path);
    double limit=dispatch.authority(t.service.id,sections,t.lead(),t.tail(),horizon,t.emergency);
    if(limit<t.authority) {
        t.authority=limit;
        safety.message="Waiting for clear railway section";
    }
    if(projectionNetwork.lock()!=path.network || offRoute.size()>2*in.gates.size()) {
        offRoute.clear();
        projectionNetwork=path.network;
    }
    for(auto& [id,gate]:gates) gate.visible=false;
    for(auto& report:in.gates) {
        auto it=gates.find(report.id);
        if(it==gates.end()) {
            if(auto miss=offRoute.find(report.id);miss!=offRoute.end()) {
                const auto& old=miss->second;
                if(old.x==report.x && old.y==report.y && old.layer==report.layer) continue;
                offRoute.erase(miss);
            }
            double s=project(path,report);
            if(s<0) {
                offRoute.emplace(report.id,report);
                continue;
            }
            it=gates.emplace(report.id,Crossing{s}).first;
        }
        auto& gate=it->second;
        gate.half=report.half;
        gate.visible=true;
        bool current=report.revision==in.revision;
        gate.clear=current && report.clear;
        gate.controller.travel=current && report.closed?1:0;
        gate.controller.warning=0;
        gate.controller.requested=current && report.closed;
    }
    for(auto& [id,gate]:gates) {
        const double delta=(gate.s-t.lead())*t.direction;
        bool needed=delta<=horizon+gate.half && delta>=-occupied-gate.half-3;
        bool protectedGate=dispatch.protectCrossing(id,t.service.id,needed,t.emergency);
        if(!gate.visible) {
            // When the scenery unloads, retain the last road clearance.
            // A known obstruction needs a new clear report, even off camera.
            gate.controller.request(protectedGate);
            gate.controller.advance(float(dt),!gate.clear);
            if(protectedGate && gate.controller.closed()) safety.remoteClosed.insert(id);
        }
        if(protectedGate) safety.holds.insert(id);
        if(!needed) continue;
        if((!gate.controller.closed() || !gate.clear) && delta>0)
            t.authority=std::min(t.authority,std::max(0.,delta-gate.half-3));
    }
    points(in,safety,dt);
}
void Simulation::points(const Input& in,Safety& safety,double dt) {
    auto network=train?train->path.network:last;
    if(!network) return;
    double nearest=in.pickedLever?.25:12;
    Point* manual=nullptr;
    auto& net=*network;
    for(size_t i=0;i<net.points.size();++i) {
        auto& sw=net.points[i];
        auto pivot=net.curves[sw.through].at(sw.throughDistance);
        auto& state=switches[i];
        double d=length(in.pickedLever.value_or(in.eye)-pivot.position-cross(pivot.up,pivot.tangent)*2.5);
        if(d<nearest) {nearest=d;manual=&state;}
        if(!train) {state.advance(dt);continue;}
        auto& t=*train;
        const auto& path=t.path;
        const double occupied=std::abs(t.lead()-t.tail());
        const double horizon=25+t.speed*(9+t.service.length/230)+t.speed*t.speed/1.1;
        bool protect=false,branch=false;
        double approach=path.metres;
        for(size_t j=0;j<path.legs.size();++j) {
            auto& l=path.legs[j];
            auto& e=net.edges[l.edge];
            if(e.route!=sw.through || sw.throughDistance<std::min(e.from,e.to) ||
               sw.throughDistance>std::max(e.from,e.to)) continue;
            auto distance=l.start+std::abs(sw.throughDistance-e.from);
            const double delta=(distance-t.lead())*t.direction;
            if(delta>horizon || delta< -occupied-10) continue;
            protect=true;
            approach=std::min(approach,delta);
            if(j && e.from==sw.throughDistance)
                branch|=net.edges[path.legs[j-1].edge].route==sw.branch;
            if(j+1<path.legs.size() && e.to==sw.throughDistance)
                branch|=net.edges[path.legs[j+1].edge].route==sw.branch;
        }
        if(protect) {
            state.request(branch,t.service.id);
            if(!state.confirmed(t.service.id,branch)) t.authority=std::min(t.authority,std::max(0.,approach-5));
        } else if(!t.emergency && state.owner==t.service.id) state.owner=0;
        state.advance(dt);
    }
    if(in.throwNumber!=command) {
        command=in.throwNumber;
        if(!manual) safety.message="No turnout lever within 12 m";
        else {
            auto result=manual->request(!manual->reverse);
            if(result==Point::Result::failed) safety.message="Point detector failed";
            if(result==Point::Result::accepted) safety.message=manual->reverse?"Setting diverging route":"Setting straight route";
            if(result==Point::Result::locked) safety.message="Points locked by train";
            if(result==Point::Result::moving) safety.message="Points already moving";
        }
    }
}
void Simulation::transfer(const Manifest& loads) {
    if(loads.serial<=accepted) return;
    auto& t=*train;
    std::map<Id,size_t> decks;
    for(size_t i=0;i<t.bodies.size();++i) {
        auto& car=t.service.cars[i];
        if(!wagonBoxes(car.type).empty()) decks.emplace(wagonId(t.service.id,car.id),i);
        t.bodies[i].payload=0;
    }
    rejected.clear();
    t.payloadMass=0;
    for(auto [crate,carrier]:loads.carriers) {
        auto item=decks.find(carrier);
        if(!crate || item==decks.end()) {rejected.insert(crate);continue;}
        t.bodies[item->second].payload+=delivery::Body::mass;
        t.payloadMass+=delivery::Body::mass;
    }
    accepted=loads.serial;
}

std::shared_ptr<Simulation::Safety> Simulation::advance(const Input& in,unsigned ticks,double dt) {
    auto result=std::make_shared<Safety>();
    result->revision=in.revision;
    result->tick=clockTick+=ticks;
    try {
        rebase(in);
        if(in.online && in.network && !in.network->edges.empty()) provider.request(in.origin);
        auto data=provider.latest.load();
        bool published=in.network && last!=in.network;
        bool changed=data!=records || published;
        if(data!=records) {
            records=data;
            if(data) {
                std::erase_if(regions,[&](auto& r){return r->tile==data->tile;});
                regions.push_back(data);
                if(regions.size()>9) regions.erase(regions.begin());
            }
        }
        if(published) {
            last=in.network;
            if(train) {
                // A remote publication may cover an unrelated district.
                auto before=train->path;
                bool relevant=std::ranges::any_of(before.legs,[&](auto& leg) {
                    auto& source=before.network->curves[before.network->edges[leg.edge].route].source;
                    return std::ranges::any_of(last->curves,[&](auto& c) {
                        return source.id && c.source.id==source.id && c.source.layer==source.layer;
                    });
                });
                if(train->refresh(last)) {
                    sections.clear();
                    held=false;
                    for(auto& [id,gate]:gates) gate.s=before.remap(train->path,gate.s);
                    for(auto& sample:history) sample.s=before.remap(train->path,sample.s);
                } else if(relevant || train->select(in.eye,in.close,in.reach)!=Train::Detail::point) {
                    held=true;
                    std::tie(confirmedFrom,confirmedTo)=confirmedRange(*train,last);
                }
            }
        }
        if(changed && last) {
            mapStations.reset();
            Places places;
            auto here=world::tileFor(in.origin,12);
            for(auto& region:regions) {
                auto tile=region->tile;
                if(tile.zoom==here.zoom && std::abs(int(tile.x)-int(here.x))<=1 &&
                   std::abs(int(tile.y)-int(here.y))<=1)
                    places.insert(places.end(),region->stops.begin(),region->stops.end());
            }
            world::LocalFrame frame(in.origin);
            if(!train && in.network) {
                auto schedule=Service::load(paths::resources()/"assets/railway"/
                    (in.liveOnly?"live.xml":"services.xml"));
                pending=schedule.live?"Waiting for connected station platforms":"Waiting for a railway long enough for the train";
                auto acceptable=[&](const Path& route) {
                    auto candidate=schedule;
                    if(!schedule.live) return bindStops(candidate,route,{});
                    auto found=match(places,frame,route,candidate.length);
                    return bindStops(candidate,route,found);
                };
                auto path=Path::select(last,in.eye,std::max(400.,schedule.length*5),acceptable);
                if(!path.legs.empty()) {
                    sites=match(places,frame,path,schedule.length);
                    if(bindStops(schedule,path,sites)) {
                        train.emplace(std::move(schedule),std::move(path),in.utc);
                        pending.clear();
                        result->message="Rail service ready at "+train->service.stops.front().name;
                    }
                }
            } else if(train && !places.empty()) {
                sites=match(places,frame,train->path,train->service.length);
            }
        }
        if(!train) {
            points(in,*result,dt*ticks);
            if(result->message.empty() && in.liveOnly) result->message=pending;
            return result;
        }
        auto& t=*train;
        transfer(in.loads);
        result->accepted=accepted;
        result->rejected=rejected;
        const auto level=t.select(in.eye,in.close,in.reach);
        protect(in,*result,dt*ticks);
        if(in.recoverNumber!=recovery) {
            recovery=in.recoverNumber;
            bool clear=!held && in.network==t.path.network && t.authority>5;
            for(auto id:result->holds) {
                auto gate=std::ranges::find(in.gates,id,&Gate::id);
                if(gate==in.gates.end() || gate->revision!=in.revision || !gate->closed || !gate->clear) clear=false;
            }
            for(auto& [key,sw]:switches) if(sw.owner && sw.owner!=t.service.id) clear=false;
            result->message=t.recover(clear)?"Train recovered":"Recovery needs a stationary wreck and clear track";
        }
        accumulated+=dt*ticks;
        const double step=t.emergency?dt:level==Train::Detail::point?.2:level==Train::Detail::far?.05:dt;
        while(accumulated+1e-10>=step) {
            accumulated-=step;
            t.step(step,in.utc-accumulated,level);
            if(level==Train::Detail::point && !t.emergency) {
                history.push_back({t.centre,t.boiler.steam,t.boiler.fire,step,in.wind});
                if(history.size()>35) history.pop_front();
            }
        }
        // The atlas must survive an exhausted upload ring and point-only
        // simulation. Sample only the locomotive, even on a long consist.
        const auto local=[](Vec p){return Vector3{float(p.x),float(p.y),float(p.z)};};
        if(!mapStations) {
            auto stops=std::make_shared<std::vector<Atlas::Stop>>();
            eachStation(t,[&](double s,const std::string& name){
                stops->push_back({local(t.path.at(s).position),name});
            });
            mapStations=std::move(stops);
        }
        result->atlas.stations=mapStations;
        if(!t.terminated) {
            const auto pose=t.pose(t.driver);
            result->atlas.train=Atlas::Locomotive{t.service.id,local(pose.position),
                float(std::atan2(pose.tangent.y,pose.tangent.x))};
        }
        result->decks=decks(in);
        exhaust(in,level,ticks*dt);
        if(t.emergency && result->message.empty()) result->message="Derailment. Shift + Y to recover when stopped";
    } catch(const std::exception& e) {
        error=e.what();
        result->message=error;
    }
    return result;
}
}
