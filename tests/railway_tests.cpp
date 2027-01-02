#include <set>
#include "railway/motion.hpp"
#include "railway_fixture.hpp"
#include "railway/dynamics.hpp"
#include "common/paths.hpp"
#include "railway/worker.hpp"
#include "world/route_window.hpp"
#include <iostream>
#include <fstream>

using namespace SimulatorSandbox;

namespace {
using namespace world::routes;
void require(bool ok,const char* why) {
    if(!ok) throw std::runtime_error(why);
}

struct Probe {
    struct Input { uint64_t revision=0; };
    struct Safety { uint64_t revision; unsigned count; };
    using Visual=Input;
    unsigned count=0;
    auto advance(Input input,unsigned steps,double dt) {
        count+=steps;
        return std::make_shared<Safety>(input.revision,count);
    }
    auto draw(Input input) {return std::make_shared<Visual>(input);}
};
void runningGear() {
    using namespace trains;
    const auto& d=spec(Type::tank);
    require(d.length==10.7 && d.height==4.2 && d.wheelRadius(3)==.5 &&
            std::abs(d.axle[1]-d.axle[0]-1.65)<1e-8 && std::abs(d.axle[2]-d.axle[1]-1.65)<1e-8 &&
            std::abs(d.axle[3]-d.axle[2]-2.7)<1e-8,"T 9.3 drawing");
    double low=10,high=-10;
    for(int i=-720;i<=720;++i) {
        double angle=i*std::numbers::pi/180;
        t93::Motion left(angle,1),right(angle,-1);
        require(std::abs(left.dx*right.dx+left.dz*right.dz)<1e-12,"quartering");
        for(double side:{-1.,1.}) {
            t93::Motion gear(angle,side);
            double a=gear.wheelAngle(side);
            require(std::abs(gear.dx-side*t93::crank*std::cos(a))<1e-12 &&
                std::abs(gear.dz-side*t93::crank*std::sin(a))<1e-12,"crank pin misses rod");
            double x=t93::Motion::slide(.062,gear.dz);
            require(std::abs(std::hypot(x,.062,gear.dz)-t93::rod)<1e-10,"slider closure");
            low=std::min(low,gear.dx+x);
            high=std::max(high,gear.dx+x);
        }
    }
    require(std::abs(high-low-.630)<1e-10,"piston stroke");
}
void workers() {
    trains::Worker<Probe> worker;
    worker.submit({2},.5);
    worker.submit({1},.5);
    worker.submit({2},.5);
    for(int i=0;i<1000;++i) {
        auto state=worker.control();
        if(state && state->count==120 && worker.frame(2)) {
            require(state->revision==2 && !worker.frame(1),"stale worker data");
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    throw std::runtime_error("worker lost time");
}
void reservations() {
    trains::Dispatcher signals;
    // Two approaches converge onto the same section and leave on separate loops.
    std::array<trains::Block,3> east{{{11,0,100},{12,100,250},{13,250,450}}};
    std::array<trains::Block,3> west{{{21,0,100},{12,100,250},{23,250,450}}};
    auto clear=[](double distance){return std::isinf(distance);};
    require(clear(signals.authority(1,east,85,40,40,false)) &&
            signals.authority(2,west,265,305,40,false)==10,"opposing single line");
    require(clear(signals.authority(1,east,266,222,40,false)) && signals.locks.at(12)==1,"premature release");
    require(clear(signals.authority(1,east,222,266,40,false)) && signals.locks.at(12)==1,"reversal");
    signals.authority(1,east,320,270,40,true);
    require(signals.locks.at(12)==1,"wreck lost protection");
    signals.authority(1,east,320,270,40,false);
    require(clear(signals.authority(2,west,265,305,40,false)) && signals.locks.at(12)==2,"tail release");
    trains::Dispatcher diamond;
    std::array<trains::Block,2> one{{{1,0,400},{3,160,180}}},two{{{2,0,400},{3,110,130}}};
    require(clear(diamond.authority(1,one,135,90,35,false)) &&
            diamond.authority(2,two,90,44,35,false)==15,"diamond conflict");
    diamond.authority(1,one,236,190,35,false);
    require(clear(diamond.authority(2,two,90,44,35,false)),"diamond clearance");
    trains::Dispatcher blocked;
    blocked.reserve(9,{13});
    blocked.grant();
    require(blocked.authority(1,east,85,40,40,false)==10 && !blocked.locks.contains(12),
            "entered without exit");
    trains::Dispatcher dispatcher;
    require(dispatcher.protectCrossing(74,7,true,false) && dispatcher.protectCrossing(74,8,true,false) &&
            dispatcher.protectCrossing(74,7,false,false) && dispatcher.protectCrossing(74,8,false,true) &&
            !dispatcher.protectCrossing(74,8,false,false) && dispatcher.crossingUsers.empty(),
            "crossing released under second train or wreck");
    dispatcher.reserve(7,{1,2});
    dispatcher.reserve(8,{2,1});
    dispatcher.grant();
    require(dispatcher.locks.at(2)==7 && dispatcher.queue.size()==1,"opposing services");
    auto& point=dispatcher.points[2];
    point.request(true,7);
    point.advance(.4);
    require(!point.confirmed(7,true) && point.fraction==.5,"unseated blade");
    point.advance(.5);
    require(point.confirmed(7,true) && point.request(false)==trains::Point::Result::locked,"locked lever");
    dispatcher.release(7,1);
    dispatcher.grant();
    require(!dispatcher.locks.contains(1),"partial reservation");
    dispatcher.release(7,2);
    dispatcher.grant();
    require(dispatcher.locks.at(1)==8 && dispatcher.queue.empty(),"waiting service");
}
trains::Path testLine(double radius=0,double bank=0) {
    Resolution line;
    Curve c{};
    c.source.mode=Mode::rail;
    c.source.id=900;
    for(int i=0;i<=1200;++i) {
        double s=i,angle=radius?s/radius:0;
        Vec x{std::cos(angle),std::sin(angle),0};
        Vec p=radius?Vec{radius*x.y,radius*(1-x.x),0}:Vec{s,0,0};
        Vec y{-x.y,x.x,0};
        Vec up=unit(Vec{0,0,1}-y*bank);
        c.stations.push_back({p,x,up,s,2,s});
    }
    line.curves.push_back(c);
    auto net=std::make_shared<trains::Network>(graph(line),line.curves);
    return trains::Path::select(net,{},500);
}
void suspension() {
    using namespace trains;
    Service cars;
    cars.add(Type::open);
    cars.add(Type::tank);
    cars.add(Type::stake);
    cars.speed=13;
    cars.repeat=900;
    cars.stops={{"A",.23,0,5},{"B",.82,300,5}};
    auto make=[&](double speed,Path path) {
        Train train(cars,path,0);
        train.bodies.back().payload=9000;
        train.payloadMass=9000;
        train.waiting=false;
        train.stop=1;
        train.speed=speed;
        return train;
    };
    for(double speed:{4.,9.,12.}) for(double bank:{0.,-.06}) {
        auto train=make(speed,testLine(64,bank));
        for(int i=0;i<640;++i) train.step(1./120,i/120.,Train::Detail::near);
        auto& b=train.bodies.back();
        require(!train.emergency && b.wheelLoad[0]>0 && b.wheelLoad[1]>0 &&
            std::abs(b.roll.x)<.17 && std::abs(b.pitch.x)<.1 &&
            std::abs(b.yaw.x)<.06 && std::abs(b.bounce.x)<.08 && std::abs(b.sway.x)<.11,
            "unstable suspension");
        train.path=testLine();
        for(int i=0;i<400;++i) train.step(1./120,10+i/120.,Train::Detail::near);
        require(std::abs(b.roll.x)<.001 && std::abs(b.sway.x)<.009,"unsettled on straight");
    }
    for(auto level:{Train::Detail::far,Train::Detail::point}) {
        auto unsafe=make(22,testLine(64));
        double dt=level==Train::Detail::point?.2:.05;
        for(int i=0;i<4;++i) unsafe.step(dt,dt*i,level);
        require(unsafe.emergency && unsafe.bodies.back().derailed && unsafe.bodySteps,"no hazard promotion");
    }
    auto wreck=make(22,testLine(64));
    for(int i=0;i<65;++i) wreck.step(1./120,i/120.,Train::Detail::near);
    auto& b=wreck.bodies.back();
    require(wreck.emergency && b.derailed && b.grounded && length(b.freeVelocity)>15 &&
        length(b.freePose.position-wreck.path.at(wreck.position(2)).position)>.3,"unsafe curve stayed on rails");
    require(!wreck.recover(true),"recovered while moving");
    for(int i=0;i<2000;++i) wreck.step(1./120,1+i/120.,Train::Detail::point);
    require(wreck.settled() && b.derailed && !wreck.recover(false),"wreck not protected");
    require(wreck.recover(true) && !wreck.emergency && !b.derailed && b.payload==9000,"recovery lost cargo");
}
void couplings() {
    using namespace trains;
    Service cars;
    cars.stops={{"A",.25,0,0},{"B",.78,90,10}};
    cars.speed=14;
    cars.repeat=400;
    for(int i=0;i<32;++i) cars.add(i==4?Type::tank:Type::covered);
    auto path=testLine();
    auto run=[&](int hz) {
        Train train(cars,path,0);
        train.speed=10;
        train.brakeDemand=1;
        double distance=0,compression=0;
        for(int j=0;j<hz*17;++j) {
            double before=train.speed;
            train.dynamics(1./hz);
            distance+=(before+train.speed)*.5/hz;
            if(j==hz/5) require(train.bodies[4].brake>train.bodies.front().brake &&
                train.bodies.front().brake>train.bodies.back().brake,"pipe did not propagate from engine");
            double net=0;
            for(auto& car:train.bodies) {
                net+=car.force;
                compression=std::max(compression,car.compression);
            }
            if(train.speed>0) require(std::abs(net-(train.speed-before)*hz*cars.mass)<1e-4,"internal force imbalance");
        }
        require(compression>0 && compression<.12 && train.speed==0 && distance>50 && distance<90,
                "buffer run-in or stop outside bounds");
        return distance;
    };
    double coarse=run(120),fine=run(240);
    require(std::abs(coarse-fine)<.25,"long train stopping distance did not converge");
}

void fixture(bool reverse) {
    railway_fixture::District district(reverse);
    auto& track=district.track;
    auto id=[&](size_t i){return *track.curves.at(i).source.id;};
    require(track.turnouts.size()==1 && id(track.turnouts[0].branch)==102 &&
            id(track.turnouts[0].through)==101,"turnout");
    std::set<std::pair<unsigned,unsigned>> contacts;
    for(auto& g:track.contacts) contacts.insert(std::minmax(id(g.a),id(g.b)));
    require(contacts==decltype(contacts){{101,102},{101,103},{101,104}},"contact set");
    for(auto& car:trains::fleet) {
        require(car.width<3.3 && car.height<4.4 && trains::bufferHeight<trains::deckHeight &&
                trains::bufferOffset<car.width/2,"loading gauge or buffers");
        for(int i=0;i<car.count;++i)
            require(std::abs(car.axle[i])+car.wheelRadius(i)<car.length/2 &&
                    (i==0 || car.axle[i]-car.axle[i-1]>car.radius*2),"axle spacing");
        for(double s:district.markers)
            require(s>car.length && s+car.length<track.curves[track.turnouts[0].through].length(),"berth length");
    }
    const auto& line=track.curves[track.turnouts[0].through];
    auto clipped=Window{{0,0},55}.runs(line).at(0);
    require(!clipped.distanceAtSource(0),"source outside clip");
    for(double d=2;d<clipped.length()-2;d+=.75) {
        auto p=clipped.at(d);
        auto s=line.distanceAtSource(p.sourceParameter).value();
        auto q=line.at(s);
        require(length(p.position-q.position)<1e-8 && dot(p.up,q.up)>.999999,"clip changed rail frame");
        Edge back{track.turnouts[0].through,line.length(),0,{}};
        auto r=pose(back,track.curves,line.length()-s);
        require(dot(p.tangent,r.tangent)<-.999999 && length(p.edge(1)-r.edge(-1))<1e-8,"reverse frame");
    }
    for(auto& p:clipped.stations) p.position=p.position+Vec{30000,-40000,0};
    auto p=clipped.at(20),q=line.at(clipped.sourceOffset+20);
    require(length(p.position-q.position-Vec{30000,-40000,0})<1e-8 && dot(p.up,q.up)>.999999,"rebase");
    auto t=track.turnouts.front();
    // Another contact of the same two ways must not admit transfers.
    track.contacts.push_back({t.through,t.branch,0,{},false,210,210,39,39});
    trains::Network net(graph(track),track.curves,track.turnouts,track.contacts);
    require(net.curves.size()==3 && net.points.size()==1,"rail publication");
    size_t branches=0;
    for(auto& e:net.edges) for(size_t j:e.exits) {
        auto& next=net.edges[j];
        if(e.route==next.route) {
            require((e.to-e.from)*(next.to-next.from)>0,"implicit reversal");
            continue;
        }
        require(length(net.curves[e.route].at(e.to).position-line.at(t.throughDistance).position)<.001,
                "illegal transfer at diamond");
        ++branches;
    }
    require(branches==2,"turnout legal directions");
    auto active=std::make_shared<trains::Network>(net);
    auto path=trains::Path::select(active,{},460);
    require(path.metres>590 && path.legs.size()==2,"main line continuity");
    auto schedule=trains::Service::load(paths::resources()/"assets/railway/services.xml");
    require(schedule.cars.size()==5 && schedule.cars[3].reversed,"scheduled consist");
    {
        auto file=std::filesystem::temp_directory_path()/("service-"+std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count())+".xml");
        auto valid=paths::resources()/"assets/railway/live.xml";
        std::ifstream stream(valid);
        std::string xml{std::istreambuf_iterator<char>(stream),{}};
        auto invalid=[&](std::string token,std::string bad) {
            auto broken=xml;
            broken.replace(broken.find(token),token.size(),bad);
            std::ofstream(file)<<broken;
            try {trains::Service::load(file);}
            catch(const std::runtime_error&) {return;}
            throw std::runtime_error("accepted malformed service "+bad);
        };
        invalid("00:05:00","00:65:00");
        invalid("00:05:00","-0:03:00");
        invalid("1800","1800abc");
        invalid("rail-t93","rail-a2");
        invalid("0.50","0.15");
        invalid("13.8","NaN");
        invalid("1800","120");
        invalid("rail-c3","missing");
        invalid("live\" repeat","unknown\" repeat");
        std::filesystem::remove(file);
        auto midnight=schedule;
        midnight.utcOffset=10;
        trains::Train late(midnight,path,86389);
        double utc=86389,release=0;
        int reversals=0;
        for(int tick=0;tick<4350;++tick) {
            utc+=.2;
            if(tick==20) utc-=16;
            if(tick==300) utc+=100;
            bool waiting=late.waiting;
            double departure=late.departure();
            int direction=late.direction;
            auto events=late.arrivals;
            late.authority=tick<450?0:10000;
            late.step(.2,utc,trains::Train::Detail::point);
            if(late.direction!=direction) ++reversals;
            if(events!=late.arrivals) {
                require(late.arrivals==events+1 && std::abs(late.centre-late.markers[late.stop])<1,
                        "late or skipped marker");
                release=late.clock+late.service.stops[late.stop].dwell;
            }
            if(waiting && !late.waiting)
                require(utc>=departure && late.clock>=release,"early departure after clock edit");
            if(tick<450) require(late.centre==late.markers.front(),"departed against signal");
            if(reversals==2) break;
        }
        require(late.arrivals==4 && reversals==2 && late.stop==1,"delayed return across midnight");
    }
    auto start=[&](double payload,double grip,int direction=1) {
        trains::Train t(schedule,path,0);
        t.direction=direction;
        t.grip=grip;
        t.bodies.back().payload=payload;
        t.throttle=1;
        for(int i=0;i<240;++i) t.dynamics(1./120);
        return t;
    };
    auto dry=start(0,.22),wet=start(0,.08),heavy=start(15000,.22);
    require(dry.speed>heavy.speed && wet.speed<dry.speed &&
            wet.bodies.front().spin>dry.bodies.front().spin,"load or wheel slip");
    auto descending=start(0,.22,-1);
    require(descending.speed>dry.speed,"descending grade failed to assist traction");
    double total=0;
    for(auto& car:dry.bodies) total+=car.force;
    require(total>0 && dry.bodies[0].shift>dry.bodies.back().shift,"draft direction");
    dry.throttle=0;
    dry.brakeDemand=1;
    dry.dynamics(1./120);
    require(dry.bodies.front().brake>dry.bodies.back().brake,"instantaneous pipe");
    double distance=0;
    for(int j=0;j<600;++j) {
        distance+=dry.speed/120;
        dry.dynamics(1./120);
    }
    require(dry.speed==0 && distance>.1 && distance<4,"service brake");
    dry.throttle=1;
    dry.speed=10;
    dry.boiler.pressure=12;
    require(std::abs(dry.effort()-32300)<1,"power limit");
    trains::Service mixed;
    mixed.stops=schedule.stops;
    mixed.add(trains::Type::tank);
    require(mixed.fits(500),"light engine");
    for(int i=0;i<200;++i) mixed.add(trains::Type::covered);
    require(!mixed.fits(500) && mixed.fits(20000) && mixed.cars.back().id==201,"long train berth");
    for(auto detail:{trains::Train::Detail::point,trains::Train::Detail::far,trains::Train::Detail::near}) {
        trains::Train train(schedule,path,0);
        const double dt=detail==trains::Train::Detail::point?.2:detail==trains::Train::Detail::far?.05:1./120;
        train.bodies.back().payload=train.payloadMass=35;
        int stops[]={0,1,2,1,0};
        double lastDeparture=0;
        bool braking=false;
        double previousSpin=0;
        bool wasStopped=true;
        for(double time=0;time<580 && train.arrivals<4;time+=dt) {
            train.authority=10000;
            auto wasWaiting=train.waiting;
            auto due=train.departure();
            train.step(dt,time,detail);
            if(wasWaiting && !train.waiting) {
                require(time>=due && time>lastDeparture,"early or duplicate departure");
                lastDeparture=time;
            }
            if(train.brakeDemand>.2 && train.speed>1) braking=true;
            if(train.waiting) require(train.arrivals<=4 && train.stop==stops[train.arrivals],"stop order");
            require(std::isfinite(train.speed) && train.speed<18,"unstable speed");
            if(detail==trains::Train::Detail::near) {
                if(train.waiting && wasStopped) require(train.bodies.front().spin==previousSpin,"wheel creep at rest");
                previousSpin=train.bodies.front().spin;
                wasStopped=train.waiting;
                for(auto& b:train.bodies) {
                    require(std::abs(b.roll.x)<.14 && std::abs(b.sway.x)<.08 && std::abs(b.pitch.x)<.08 &&
                            std::abs(b.yaw.x)<.05 && std::abs(b.bounce.x)<.1,"suspension excursion");
                }
            }
            if(train.waiting) require(std::abs(train.centre-train.markers[train.stop])<1,"stop marker");
        }
        if(train.arrivals!=4) std::cerr<<train.arrivals<<" at "<<train.centre<<" speed "<<train.speed
            <<" emergency "<<train.emergency<<" time "<<train.clock<<"\\n";
        require(train.arrivals==4 && braking && train.bodies.back().payload==35,"loaded return service");
        if(detail==trains::Train::Detail::far) {
            require(train.farSteps>0 && train.farSteps<11600 && !train.bodySteps,"distant update count");
            double expected=train.travel/trains::spec(trains::Type::tank).radius;
            train.step(1./120,580,trains::Train::Detail::near);
            require(std::abs(train.bodies.front().spin-expected)<1e-6,"return phase");
        }
        if(detail==trains::Train::Detail::point)
            require(train.pointSteps>0 && train.bodySteps==0,"point train performed wagon solves");
    }
    auto next=std::make_shared<trains::Network>(net);
    for(auto& c:next->curves) {
        double end=c.stations.back().sourceParameter;
        std::ranges::reverse(c.stations);
        for(auto& s:c.stations) s.sourceParameter=end-s.sourceParameter;
        updateFrames(c,std::vector<Vec>(c.stations.size(),{0,0,1}));
    }
    for(auto& e:next->edges) {
        e.from=next->curves[e.route].length()-e.from;
        e.to=next->curves[e.route].length()-e.to;
    }
    auto replacement=path.refresh(next);
    require(bool(replacement),"reverse publication refused");
    for(double s=70;s<175;s+=3)
        require(length(path.at(s).position-replacement->at(path.remap(*replacement,s)).position)<1e-5,
                "axle shifted on refresh");
    next->edges[path.legs.front().edge].exits.clear();
    require(!path.refresh(next),"accepted missing exit");
    track.curves[t.branch].source.access="private";
    for(auto& e:graph(track).edges) require(e.route!=t.branch,"inaccessible branch");
    district.gate.request(true);
    district.gate.advance(6,false);
    require(district.gate.closed(),"gate");
    for(double marker:district.markers)
        require(marker<track.curves[track.turnouts[0].through].length(),"stop outside line");
}
}

int main() {
    try {
        runningGear();
        couplings();
        suspension();
        workers();
        reservations();
        fixture(false);
        fixture(true);
        require(graph({}).edges.empty(),"empty district generated routes");
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
