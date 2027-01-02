#pragma once
#include "car/traffic_recovery.hpp"
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <queue>
#include <random>
#include <thread>
#include <utility>
#include <unordered_map>

namespace SimulatorSandbox {

namespace trains { struct Network; }
namespace traffic {
// Sparse grid for road segments, spawn checks and moving neighbours.
template<class T> struct Grid {
    static int cell(float x) { return int(std::floor(x/24)); }
    static std::uint64_t key(int x,int y) { return std::uint64_t(unsigned(x))<<32 | unsigned(y); }
    std::unordered_map<std::uint64_t,std::vector<T>> cells;
    void put(Vector2 p,T item) { cells[key(cell(p.x),cell(p.y))].push_back(item); }
    void visit(Vector2 p,float radius,auto visitItem) const {
        for(int y=cell(p.y-radius);y<=cell(p.y+radius);++y)
            for(int x=cell(p.x-radius);x<=cell(p.x+radius);++x) {
                const auto it=cells.find(key(x,y));
                if(it!=cells.end()) for(const auto& item:it->second) visitItem(item);
            }
    }
};

// Only immutable, graded lane samples cross the thread boundary. No
// references into the mutable terrain, scene, vehicles or Vulkan buffers.
struct Roads {
    struct Lane {
        int start,end;
        std::vector<Sample> samples;
        float length=0;
        std::vector<float> along;
    };
    struct Segment { int lane; size_t index; };
    std::shared_ptr<const trains::Network> rail;
    std::vector<Lane> lanes;
    std::vector<std::vector<int>> exits;
    std::vector<float> cumulative;
    struct Link { int lane; float distance; };
    std::vector<std::vector<Link>> links;
    Grid<Segment> segments;
    void add(Lane lane) {
        if(lane.samples.size()<2) return;
        lane.along.reserve(lane.samples.size());
        lane.along.push_back(0);
        for(size_t i=1;i<lane.samples.size();++i) {
            lane.length+=Vector2Distance(lane.samples[i-1].p,lane.samples[i].p);
            lane.along.push_back(lane.length);
        }
        if(lane.length<.05f) return;
        const int id=int(lanes.size());
        for(size_t i=1;i<lane.samples.size();++i) {
            const auto a=lane.samples[i-1].p,b=lane.samples[i].p;
            const int n=std::max(1,int(std::ceil(Vector2Distance(a,b)/12)));
            for(int j=0;j<n;++j) segments.put(Vector2Lerp(a,b,(j+.5f)/n),{id,i});
        }
        if(lane.start>=0) exits.at(lane.start).push_back(id);
        cumulative.push_back((cumulative.empty() ? 0 : cumulative.back())+lane.length);
        lanes.push_back(std::move(lane));
    }
    static Vector2 entry(const Lane& l) {
        return Vector2Normalize(Vector2Subtract(l.samples[1].p,l.samples.front().p));
    }
    static Vector2 exit(const Lane& l) {
        return Vector2Normalize(Vector2Subtract(l.samples.back().p,l.samples[l.samples.size()-2].p));
    }
    std::pair<int,float> locate(const Pose& car,bool opposite=false) const {
        int best=-1;
        float distance=opposite ? 49.f : 9.f,along=0;
        segments.visit(car.p,10,[&](Segment segment){
            const auto& lane=lanes[segment.lane];
            const size_t j=segment.index;
            const auto a=lane.samples[j-1],b=lane.samples[j];
            const auto axis=Vector2Normalize(Vector2Subtract(b.p,a.p));
            if(Vector2DotProduct(axis,car.forward)*(opposite ? -1 : 1)<.55f) return;
            if(std::abs(a.z-car.z)>4 && std::abs(b.z-car.z)>4) return;
            const float s=std::clamp(Vector2DotProduct(Vector2Subtract(car.p,a.p),axis),0.f,lane.along[j]-lane.along[j-1]);
            const float d=Vector2DistanceSqr(car.p,Vector2Add(a.p,Vector2Scale(axis,s)));
            if(d<distance) { distance=d; best=segment.lane; along=s+lane.along[j-1]; }
        });
        return {best,along};
    }

    // Distance and geometry use the same cubic. U-turns are reserved for
    // dead ends, where the opposite lane is the only way back.
    static float turn(const Lane& lane,const Lane& next,Route* result=nullptr) {
        const auto a=lane.samples.back(),b=next.samples.front();
        const float distance=Vector2Distance(a.p,b.p);
        if(distance<.05f) return 0;
        const auto u=exit(lane),v=entry(next);
        const float cosine=Vector2DotProduct(u,v);
        const float handle=cosine<-.65f ? 3.4f : distance*(cosine>.8f ? .33f : .52f);
        const auto p=Vector2Add(a.p,Vector2Scale(u,handle)),q=Vector2Subtract(b.p,Vector2Scale(v,handle));
        const int steps=std::max(8,int(std::ceil(distance)));
        Vector2 previous=a.p;
        float run=0;
        for(int k=1;k<=steps;++k) {
            const float f=float(k)/steps;
            const auto mid=Vector2Lerp(p,q,f);
            const auto pos=Vector2Lerp(Vector2Lerp(Vector2Lerp(a.p,p,f),mid,f),
                                        Vector2Lerp(mid,Vector2Lerp(q,b.p,f),f),f);
            run+=Vector2Distance(previous,pos);
            previous=pos;
            if(result) result->add({pos,std::lerp(a.z,b.z,f),std::lerp(a.bank,b.bank,f),
                std::min({a.limit,b.limit,cosine>.9f ? 10.f : cosine<-.65f ? 2.f : 5.f})});
        }
        return run;
    }
    // Solve the turn geometry only once per map, not once per search.
    void connect() {
        links.clear();
        links.resize(lanes.size());
        for(size_t i=0;i<lanes.size();++i) {
            const auto& lane=lanes[i];
            if(lane.end<0) continue;
            const auto& choices=exits[lane.end];
            for(int k:choices) {
                const auto& next=lanes[k];
                if(choices.size()>1 && Vector2DotProduct(exit(lane),entry(next))<-.65f) continue;
                links[i].push_back({k,turn(lane,next)+next.length});
            }
        }
    }

    // Dijkstra over directed lanes. For an ambient trip, randomly select
    // among settled, reachable endpoints outside a 2 km circle centred at
    // the actual start, not the beginning of the start lane or the odometer.
    static constexpr float minimumTrip=2000;
    Route plan(int start,std::mt19937& random,int destination,Vector2 origin={},int closed=-1) const {
        if(start<0 || size_t(start)>=links.size() || start==closed) return {};
        struct Step { float cost=std::numeric_limits<float>::max(); int previous=-1; };
        std::vector<Step> best(lanes.size());
        using Item=std::pair<float,int>;
        std::priority_queue<Item,std::vector<Item>,std::greater<>> queue;
        queue.emplace(0.f,start);
        best[start]={0,-1};
        int goal=-1,candidates=0;
        while(!queue.empty()) {
            const auto [cost,i]=queue.top();
            queue.pop();
            if(cost>best[i].cost) continue;
            const auto& lane=lanes[i];
            if(destination==i) { goal=i; break; }
            if(destination<0 && lane.length>10 && !links[i].empty() &&
               Vector2DistanceSqr(origin,lane.samples.back().p)>=minimumTrip*minimumTrip) {
                if(random()%++candidates==0) goal=i;
                if(candidates>=32) break;
            }
            for(const auto& edge:links[i]) {
                const float total=cost+edge.distance;
                if(edge.lane==closed || best[edge.lane].cost<=total) continue;
                best[edge.lane]={total,i};
                queue.emplace(total,edge.lane);
            }
        }
        if(goal<0) return {};
        std::vector<int> path;
        for(int i=goal;i>=0;i=best.at(i).previous) path.push_back(i);
        std::ranges::reverse(path);
        Route route;
        route.destination=goal;
        for(size_t i=0;i<path.size();++i) {
            const auto& lane=lanes[path[i]];
            if(i) {
                const auto& before=lanes[path[i-1]];
                const float enter=route.length();
                if(turn(before,lane,&route)>.05f)
                    route.crossings.push_back({lane.start,enter,route.length()});
            }
            for(const auto& s:lane.samples) route.add(s);
        }
        return route;
    }
};

// Unlike the open road network, the static obstructions are a bounded
// snapshot. Replacing thousands of hash nodes and per-cell allocations
// on each streamed footprint update stalls the presentation thread.
// Store a flat list and link it backwards so visits retain insertion order.
struct Scenery {
    static constexpr float reach=4300.f;
private:
    static constexpr auto cell=Grid<Barrier>::cell;
    std::vector<Barrier> entries;
    std::vector<unsigned> heads,next;
    int left{},right{},bottom{},top{};
    size_t index(int x,int y) const { return size_t(y-bottom)*(right-left+1)+(x-left); }
public:
    explicit Scenery(std::vector<Barrier> obstacles) : entries(std::move(obstacles)) {
        if(entries.empty()) return;
        left=right=cell(entries.front().x);
        bottom=top=cell(entries.front().y);
        for(const auto& b:entries) {
            const int x=cell(b.x),y=cell(b.y);
            left=std::min(left,x);
            right=std::max(right,x);
            bottom=std::min(bottom,y);
            top=std::max(top,y);
        }
        heads.resize(index(right,top)+1);
        next.resize(entries.size());
        for(unsigned k=unsigned(entries.size());k>0;--k) {
            const auto& b=entries[k-1];
            next[k-1]=std::exchange(heads[index(cell(b.x),cell(b.y))],k);
        }
    }
    void visit(Vector2 p,float radius,auto visitItem) const {
        if(heads.empty()) return;
        const int x0=std::max(left,cell(p.x-radius)),x1=std::min(right,cell(p.x+radius));
        const int y0=std::max(bottom,cell(p.y-radius)),y1=std::min(top,cell(p.y+radius));
        for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x)
            for(unsigned k=heads[index(x,y)];k;k=next[k-1]) visitItem(entries[k-1]);
    }
};
struct Player {
    Barrier box{};
    Vector2 velocity{};
    float mass=0;
    size_t id=0;
};
struct Reaction {
    size_t id=0;
    Vector2 velocity{};
};
struct Input {
    std::shared_ptr<const Roads> roads;
    std::vector<Barrier> obstacles;
    Vector3 eye{};
    float seconds=0,detail=150,quality=1;
    bool lights=false;
    Vector3 forward{1,0,0};
    float coneCos=.65f,reach=28000;
    std::shared_ptr<const Scenery> scenery;
    Player player;
    static constexpr size_t minimum=250,target=750;
    static size_t budget(float quality) {
        const float q=std::clamp(quality,0.f,1.f);
        return std::max(minimum,size_t(std::round(target*q*q)));
    }
    bool canSpawn(Vector3 p) const {
        const auto v=Vector3Subtract(p,eye);
        const float distance=Vector3Length(v);
        // Enclose the rectangular frustum with a cone and leave room for
        // the whole car, not just its origin, on the outside of its rim.
        return distance>detail+4 && distance<reach-4 && Vector3DotProduct(v,forward)<coneCos*distance-5;
    }
};
class Simulation {
    std::mt19937 random{1947};
    std::uint64_t serial=0;
    std::shared_ptr<const Roads> map;
    struct Resident : Driver {
        std::shared_ptr<const Roads> atlas;
        bool ambient=true;
    };
    std::vector<Resident> drivers;
    Reaction reaction;
    std::unordered_map<int,std::uint64_t> owners;
    std::vector<Barrier> nearby;
    Grid<size_t> cars;
    static float distance2(Vector3 eye,const Pose& car) {
        return Vector3DistanceSqr(eye,{car.p.x,car.p.y,car.z});
    }
    void index() {
        // Reuse occupied buckets but don't revisit the entire history
        // of a long drive on every traffic tick.
        if(cars.cells.size()>4*drivers.size()+64) cars.cells.clear();
        else for(auto& [key,items]:cars.cells) items.clear();
        for(size_t i=0;i<drivers.size();++i) cars.put(drivers[i].pose.p,i);
    }
    void nextTrip(Resident& d) {
        if(!d.ambient || d.stopped<.6f || !d.atlas || d.retry>0) return;
        auto [start,along]=d.atlas->locate(d.pose);
        auto plan=d.atlas->plan(start,random,-1,d.pose.p);
        if(plan.length()<=along+.1f) { d.retry=5; return; }
        d.assign(std::move(plan),{},along);
    }

    // At a blocked junction exclude the obstructed exit. Mid-link, look
    // for a legal return carriageway. Never teleport to the opposite lane.
    void detour(Resident& d) {
        d.stopped=0;
        if(!d.atlas) return;
        const auto& roads=*d.atlas;
        const auto [start,along]=roads.locate(d.pose);
        const auto* j=d.junction();
        const auto destination=[&] {
            auto goal=d.pose;
            goal.p=d.route.points.back().p;
            goal.z=d.route.points.back().z;
            goal.forward=d.route.tangent(d.route.length());
            return roads.locate(goal).first;
        }();
        const auto alternative=[&](int lane,int closed) {
            Route plan;
            if(destination>=0 && destination!=lane)
                plan=roads.plan(lane,random,destination,{},closed);
            if(plan.points.empty() && d.ambient)
                plan=roads.plan(lane,random,-1,d.pose.p,closed);
            return plan;
        };
        if(j && j->enter>=d.progress && j->enter-d.progress<15) {
            auto exit=d.pose;
            const auto next=d.route.at(j->exit+1);
            exit.p=next.p;
            exit.z=next.z;
            exit.forward=d.route.tangent(j->exit+1);
            const int closed=roads.locate(exit).first;
            if(closed>=0) {
                auto plan=alternative(start,closed);
                if(plan.length()>along+.1f) {
                    d.assign(std::move(plan),d.listener,along);
                    return;
                }
            }
        }
        const auto [opposite,back]=roads.locate(d.pose,true);
        auto plan=alternative(opposite,start);
        if(plan.length()<=back+.1f) return;
        const auto original=d.pose;
        d.assign(std::move(plan),d.listener,back);
        d.pose=original;
        d.pose.displaced=true;
    }

    // A real player body is not an immovable traffic barrier. Resolve
    // overlap immediately, exchange normal momentum once and coast over
    // the verge under tyre friction before planning a return to the lane.
    bool displace(Resident& d,const Player& player,float dt) {
        auto& car=d.pose;
        const auto& c=car.spec();
        const planar_contact::Footprint shape{c.centre,c.length*.5f,c.width*.5f};
        if(player.mass>0 && Vector2DistanceSqr(car.p,{player.box.x,player.box.y})<64) {
            const auto hit=planar_contact::deepest(std::span(&player.box,1),shape,car.p,car.forward,
                                                   car.z+.05f,car.z+c.height);
            if(hit.depth>0) {
                car.p=Vector2Add(car.p,Vector2Scale(hit.normal,hit.depth+.015f));
                if(!car.displaced || d.mergeUntil>0) d.drift=Vector2Scale(car.forward,car.speed);
                const auto closing=Vector2DotProduct(Vector2Subtract(player.velocity,d.drift),hit.normal);
                if(closing>0) {
                    const auto impulse=Vector2Scale(hit.normal,closing/(1/player.mass+1/c.kerb));
                    d.drift=Vector2Add(d.drift,Vector2Scale(impulse,1/c.kerb));
                    reaction.id=player.id;
                    reaction.velocity=Vector2Subtract(reaction.velocity,Vector2Scale(impulse,1/player.mass));
                }
                car.displaced=true;
                d.mergeUntil=0;
                d.retry=.45f;
            }
        }
        if(!car.displaced || d.mergeUntil>0) return false;
        car.braking=true;
        const float speed=Vector2Length(d.drift);
        if(speed>.05f) {
            car.p=Vector2Add(car.p,Vector2Scale(d.drift,dt));
            car.spin+=Vector2DotProduct(car.forward,d.drift)*dt/c.radius;
            d.drift=Vector2Scale(d.drift,std::max(0.f,1-4.5f*dt/speed));
            const auto hit=planar_contact::deepest(nearby,shape,car.p,car.forward,car.z+.05f,car.z+c.height);
            if(hit.depth>0) {
                car.p=Vector2Add(car.p,Vector2Scale(hit.normal,hit.depth+.01f));
                planar_contact::slide(hit.normal,d.drift.x,d.drift.y);
            }
            car.speed=Vector2Length(d.drift);
        } else {
            car.speed=0;
            car.rpm=720;
            if(d.retry<=0 && !rejoin(d,nearby)) d.retry=1;
        }
        return true;
    }
    void populate(const Input& in) {
        // Never retire a nearby car to meet a lower budget. A quality
        // reduction only suppresses refills as distant cars leave range.
        std::erase_if(drivers,[&](const Driver& d){return distance2(in.eye,d.pose)>in.reach*in.reach;});
        index();
        const auto cap=Input::budget(in.quality);
        if(!map || map->lanes.empty() || drivers.size()>=cap) return;
        // Bound both placement trials and route searches per update.
        int routes=0;
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(6);
        for(int attempt=0;drivers.size()<cap && attempt<128 && routes<32;++attempt) {
            if(routes && std::chrono::steady_clock::now()>=deadline) break;
            const float at=std::generate_canonical<float,24>(random)*map->cumulative.back();
            const int i=int(std::ranges::lower_bound(map->cumulative,at)-map->cumulative.begin());
            const float s=at-(i ? map->cumulative[i-1] : 0.f);
            const auto& lane=map->lanes[i];
            if(s<4 || lane.length-s<8) continue;
            const size_t k=std::ranges::upper_bound(lane.along,s)-lane.along.begin();
            const auto& a=lane.samples[k-1];
            const auto& b=lane.samples[k];
            const float t=(s-lane.along[k-1])/(lane.along[k]-lane.along[k-1]);
            const auto p=Vector2Lerp(a.p,b.p,t);
            const float z=std::lerp(a.z,b.z,t);
            if(!in.canSpawn({p.x,p.y,z})) continue;
            bool blocked=false;
            cars.visit(p,12,[&](size_t n) {
                if(Vector2DistanceSqr(drivers[n].pose.p,p)<12*12) blocked=true;
            });
            if(blocked) continue;
            ++routes;
            auto route=map->plan(i,random,-1,p);
            if(route.length()-s<18) continue;
            Resident d;
            d.atlas=map;
            d.pose.model=garage::Model(1+random()%(garage::catalogue.size()-1));
            d.assign(std::move(route),{},s);
            nearby=in.obstacles;
            if(in.scenery) in.scenery->visit(p,45,[&](const Barrier& b){nearby.push_back(b);});
            if(d.clearance(nearby,9)<9) continue;
            d.pose.id=++serial;
            d.pose.speed=std::min(7.f,d.route.at(s).limit);
            cars.put(p,drivers.size());
            drivers.push_back(std::move(d));
        }
    }
    void reserveJunctions() {
        // A grant belongs to the vehicle until its tail clears the exit.
        // Choose among simultaneous approaches in one pass, not all pairs.
        std::unordered_map<int,std::pair<float,std::uint64_t>> grants;
        for(const auto& d:drivers) {
            const auto* j=d.junction();
            if(!j || d.finished || d.pose.displaced || j->enter-d.progress>14) continue;
            const auto old=owners.find(j->id);
            const float eta=old!=owners.end() && old->second==d.pose.id ? -1e6f :
                            (j->enter-d.progress)/std::max(2.f,d.pose.speed);
            const auto candidate=std::pair{eta,d.pose.id};
            auto [it,added]=grants.emplace(j->id,candidate);
            if(!added) it->second=std::min(it->second,candidate);
        }
        owners.clear();
        for(const auto& [id,grant]:grants) owners.emplace(id,grant.second);
    }
    void step(const Input& in,float dt) {
        reserveJunctions();
        for(size_t i=0;i<drivers.size();++i) {
            auto& d=drivers[i];
            const bool distant=distance2(in.eye,d.pose)>=in.detail*in.detail;
            d.retry=std::max(0.f,d.retry-dt);
            d.pose.lights=in.lights;
            const auto* j=d.junction();
            bool wait=j && (!owners.contains(j->id) || owners.at(j->id)!=d.pose.id);
            const float radius=d.pose.displaced ? 65.f : distant ? 31.f : 24+d.pose.speed*d.pose.speed/5+d.pose.speed;
            nearby=in.obstacles;
            cars.visit(d.pose.p,radius,[&](size_t other) {
                if(other!=i && Vector2DistanceSqr(drivers[other].pose.p,d.pose.p)<radius*radius)
                    nearby.push_back(drivers[other].pose.bounds());
            });
            if(in.scenery) in.scenery->visit(d.pose.p,radius+20,[&](const Barrier& b){nearby.push_back(b);});
            if(displace(d,in.player,dt)) {
                d.pose.card=distant;
                continue;
            }
            if(d.finished) {
                d.pose.card=distant;
                d.stopped+=dt;
                nextTrip(d);
                continue;
            }
            if(j && !wait && d.progress<j->enter) {
                // Do not block the box when the outgoing lane is queued.
                const float span=j->exit-d.progress+2;
                wait=d.clearance(nearby,span)<span;
            }
            d.advance(dt,nearby,wait,distant,in.lights);
            if(!d.finished && d.stopped>60) detour(d);
        }
    }
public:
    std::uint64_t drive(Route route,std::shared_ptr<ArrivalListener> listener) {
        if(route.length()<=0) return 0;
        Resident d;
        d.ambient=false;
        d.pose.id=++serial;
        d.assign(std::move(route),std::move(listener));
        drivers.push_back(std::move(d));
        return serial;
    }
    Reaction takeReaction() { return std::exchange(reaction,{}); }
    std::vector<Pose> advance(const Input& in) {
        if(in.roads!=map) {
            map=in.roads;
            // Each driver owns its current itinerary. A terrain publication
            // does not move, reroute or delete vehicles mid-turn.
            // Keep a previous atlas only for trips whose endpoint is no
            // longer covered. Rebind the rest, preserving their itinerary.
            if(map) for(auto& d:drivers) {
                auto goal=d.pose;
                goal.p=d.route.points.back().p;
                goal.z=d.route.points.back().z;
                goal.forward=d.route.tangent(d.route.length());
                if(map->locate(goal).first>=0) d.atlas=map;
            }
            cars.cells.clear();
        }
        populate(in);
        float time=in.seconds;
        while(time>0) {
            const float dt=std::min(time,1.f/30);
            step(in,dt);
            time-=dt;
            // A batch of whole ticks can leave a rounding residue. Don't
            // run another grid rebuild and full-fleet step for a few ns.
            if(time<=1e-6f) break;
            index();
        }
        std::vector<Pose> result;
        result.reserve(drivers.size());
        for(const auto& d:drivers) result.push_back(d.pose);
        return result;
    }
};

// Render between two completed worker ticks. Residents are appended in
// increasing ID order and erased stably; a linear merge survives refills
// without ever blending an old car into a different one.
struct Playback {
    static constexpr float tick=1.f/30;
    std::vector<Pose> previous,current;
    void receive(std::vector<Pose>& published) {
        previous.swap(current);
        current.swap(published);
    }
    void sample(float fraction,std::vector<Pose>& out) const {
        out=current;
        if(fraction>=1 || previous.empty()) return;
        auto it=previous.begin();
        for(auto& car:out) {
            while(it!=previous.end() && it->id<car.id) ++it;
            if(it==previous.end()) break;
            if(it->id!=car.id || car.displaced!=it->displaced) continue;
            car.p=Vector2Lerp(it->p,car.p,fraction);
            car.z=std::lerp(it->z,car.z,fraction);
            if(Vector2DotProduct(it->forward,car.forward)>0)
                car.forward=Vector2Normalize(Vector2Lerp(it->forward,car.forward,fraction));
            if(car.card) continue;
            car.pitch=std::lerp(it->pitch,car.pitch,fraction);
            car.roll=std::lerp(it->roll,car.roll,fraction);
            car.steer=std::lerp(it->steer,car.steer,fraction);
            car.spin=it->spin+fraction*std::remainder(car.spin-it->spin,6.2831853f);
        }
    }
};

// Coalesce camera and obstacle submissions. Do not wake the worker at
// render frequency, or hold the lock while interpolating the fleet.
class Worker {
    std::mutex mutex;
    std::condition_variable_any wake;
    Input pending;
    std::vector<Pose> poses;
    Reaction reaction;
    Playback playback;
    bool ready=false;
    float elapsed=0;
    std::jthread thread{[this](std::stop_token stop) {
        Simulation simulation;
        while(!stop.stop_requested()) {
            Input input;
            {
                std::unique_lock lock(mutex);
                if(!wake.wait(lock,stop,[&]{return pending.seconds>=Playback::tick;})) return;
                input=std::exchange(pending,{});
                const int ticks=int(input.seconds/Playback::tick);
                pending.seconds=std::max(0.f,input.seconds-ticks*Playback::tick);
                input.seconds=ticks*Playback::tick;
            }
            auto frame=simulation.advance(input);
            std::scoped_lock lock(mutex);
            poses=std::move(frame);
            ready=true;
            const auto push=simulation.takeReaction();
            if(Vector2LengthSqr(push.velocity)>0) {
                if(reaction.id!=push.id) reaction={push.id,{}};
                reaction.velocity=Vector2Add(reaction.velocity,push.velocity);
            }
        }
    }};
public:
    Reaction submit(Input input,std::vector<Pose>& output) {
        Reaction result;
        const float dt=input.seconds;
        {
            std::scoped_lock lock(mutex);
            if(ready) {
                playback.receive(poses);
                ready=false;
                elapsed=pending.seconds;
            }
            input.seconds=std::min(.25f,dt+pending.seconds);
            pending=std::move(input);
            if(pending.seconds>=Playback::tick) wake.notify_one();
            result=std::exchange(reaction,{});
        }
        elapsed+=dt;
        playback.sample(elapsed/Playback::tick,output);
        return result;
    }
};
} // namespace traffic

} // namespace SimulatorSandbox
