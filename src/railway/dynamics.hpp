#pragma once
#include "railway/service.hpp"
#include <deque>

namespace SimulatorSandbox::trains {
struct Spring {
    double x=0,v=0;
    void follow(double target,double dt,double frequency=10,double damping=.72) {
        v+=dt*(frequency*frequency*(target-x)-2*damping*frequency*v);
        x+=v*dt;
    }
};
struct Body {
    double payload=0,shift=0,velocity=0,brake=0,force=0,spin=0;
    Spring roll,pitch,yaw,sway,bounce;
    double overload=0,slip=0;
    double drawForce=0,compression=0,pipe=0;
    std::array<double,2> wheelLoad{};
    bool derailed=false,grounded=false;
    Station freePose{};
    Vec freeVelocity{},reaction{};
    double gross(const Prototype& d) const {return d.mass+payload;}
};
struct Boiler {
    double pressure=11,fire=.3,steam=0;
    bool safety=false;
    void advance(double regulator,double speed,double dt) {
        fire+=(.18+.82*regulator-fire)*std::min(1.,dt/8);
        steam=regulator*(.15+.85*std::min(1.,speed/10))*pressure/12;
        if(pressure>=12) safety=true;
        if(pressure<11.4) safety=false;
        pressure=std::clamp(pressure+dt*(.083*fire-.077*steam-.009-(safety?.26:0)),0.,12.);
    }
};
struct Train {
    enum class Detail { near, far, point };
    Service service;
    Path path;
    std::vector<Body> bodies;
    std::vector<double> markers;
    std::vector<float> limits;
    Boiler boiler;
    double centre=0,speed=0,travel=0,clock=0,dwell=0,epoch=0,authority=0;
    double payloadMass=0;
    double throttle=0,brakeDemand=0,grip=.22,elapsed=0,unseenTravel=0;
    size_t driver=0;
    int direction=1,stop=0;
    bool waiting=true,terminated=false,emergency=false;
    uint64_t bodySteps=0,pointSteps=0,farSteps=0,arrivals=0;
    Detail detail=Detail::near;

    explicit Train(Service definition,Path route,double utc):service(std::move(definition)),path(std::move(route)) {
        if(!service.fits(path.metres)) throw std::invalid_argument("No safe starting berth");
        for(auto& station:service.stops) markers.push_back(station.fraction*path.metres);
        centre=markers.front();
        epoch=std::floor((utc+service.utcOffset-service.stops.front().departure)/service.repeat)*
              service.repeat-service.utcOffset;
        dwell=service.stops.front().dwell;
        bodies.resize(service.cars.size());
        while(driver<bodies.size() && service.cars[driver].type!=Type::tank) ++driver;
        if(driver==bodies.size()) throw std::invalid_argument("No locomotive");
        authority=path.metres;
        speedProfile();
    }
    double position(size_t i) const {
        return centre+service.length*.5-service.cars[i].offset+bodies[i].shift;
    }
    double end(int sign) const {
        return centre+sign*service.length*.5+(sign>0?bodies.front():bodies.back()).shift;
    }
    double lead() const {return end(direction);}
    double tail() const {return end(-direction);}
    Station pose(size_t i) const {
        return bodies[i].derailed?bodies[i].freePose:path.at(position(i));
    }
    double departure() const {
        double t=service.stops[stop].departure;
        if(!stop && direction<0) return epoch+service.repeat+t;
        return epoch+(direction==1?t:2*service.stops.back().departure-t);
    }
    bool refresh(std::shared_ptr<const Network> revision) {
        auto updated=path.refresh(std::move(revision));
        if(!updated) return false;
        const double mapped=path.remap(*updated,centre);
        if(std::abs(length(updated->at(mapped).position-path.at(centre).position))>2) return false;
        for(auto& marker:markers) marker=path.remap(*updated,marker);
        centre=mapped;
        path=std::move(*updated);
        speedProfile();
        return true;
    }
    // A conservative sphere containing the entire occupied arc. Visibility
    // checks cost one route lookup even for a very long train.
    Detail select(Vec eye,double close,double reach) const {
        const double d=length(path.at(centre).position-eye)-service.length*.5;
        if(d>reach+(detail==Detail::point?0:15)) return Detail::point;
        return d>close?Detail::far:Detail::near;
    }
    double curvature(double x) const {
        auto a=path.at(x-2),b=path.at(x+2);
        return dot(cross(a.tangent,b.tangent),a.up)/4;
    }
    // Build the envelope in both directions once per route revision. A
    // sliding minimum keeps restrictions active until the last axle clears.
    void speedProfile() {
        size_t count=size_t(std::ceil(path.metres/2))+1;
        size_t half=size_t(std::ceil(service.length/4))+1;
        limits.resize(count);
        std::deque<std::pair<size_t,double>> low;
        size_t next=0;
        for(size_t j=0;j<count;++j) {
            for(;next<count && next<=j+half;++next) {
                double x=next*2.;
                auto& net=*path.network;
                double sign=net.curves[net.edges[path.leg(x).edge].route].source.speed;
                double v2=1.05/std::max(.0001,std::abs(curvature(x)));
                if(sign) v2=std::min(v2,std::pow(sign>0?sign/3.6:-sign*.44704,2));
                while(!low.empty() && low.back().second>=v2) low.pop_back();
                low.emplace_back(next,v2);
            }
            while(low.front().first+half<j) low.pop_front();
            limits[j]=float(low.front().second);
        }
        // v² = u² + 2as, using 0.32 m/s² and two-metre cells.
        for(size_t j=1;j<count;++j) limits[j]=std::min(limits[j],limits[j-1]+1.28f);
        for(size_t j=count-1;j>0;--j) limits[j-1]=std::min(limits[j-1],limits[j]+1.28f);
    }
    void control(double dt) {
        const double remaining=std::max(0.,std::min(direction*(markers[stop]-centre),authority));
        const double delay=.55+service.length/240.;
        const double braking=std::clamp(.65*std::min(.89,grip*9.81)*service.mass/(service.mass+payloadMass)
                                  +9.81*path.at(centre).tangent.z*direction,.06,.42);
        double target=std::min({service.speed,t93::topSpeed,std::sqrt(2*braking*std::max(0.,remaining-speed*delay))});
        size_t cell=std::min(size_t(std::max(0.,centre*.5)),limits.size()-1);
        target=std::min(target,std::sqrt(double(std::min(limits[cell],limits[std::min(cell+1,limits.size()-1)]))));
        if(waiting || emergency || terminated) target=0;
        const double error=target-speed;
        throttle=std::clamp(error*1.6,0.,1.);
        brakeDemand=target==0 ? 1 : std::clamp(-error*1.7,0.,1.);
        boiler.advance(throttle,speed,dt);
    }
    double cylinderForce() const {
        // Mean effective pressure estimate for two double-acting cylinders.
        constexpr double starting=.85*1.2e6*.45*.45*(2*t93::crank)/1.35;
        return throttle*std::min(starting,t93::power/std::max(.5,speed))*boiler.pressure/12;
    }
    double effort() const {
        return std::min(cylinderForce(),grip*t93::adhesive*9.81);
    }
    static double drag(double v,double grade,double k) {
        return 9.81*(.0024+grade+.26*std::abs(k))+.000038*v*v;
    }
    // The valve is on the engine. Propagate its application and release
    // outwards in both directions using only the preceding tick's pressures.
    void brakes(double dt) {
        auto apply=[&](size_t i,size_t upstream) {
            double length=std::abs(service.cars[i].offset-service.cars[upstream].offset);
            double demand=i==driver?brakeDemand:bodies[upstream].pipe;
            auto& b=bodies[i];
            b.pipe+=(demand-b.pipe)*std::min(1.,dt/std::max(.025,length/240.));
            b.brake+=(b.pipe-b.brake)*(1-std::exp(-dt/(b.pipe>b.brake?.16:.26)));
        };
        for(size_t i=0;i<driver;++i) apply(i,i+1);
        for(size_t i=bodies.size()-1;i>driver;--i) apply(i,i-1);
        apply(driver,driver);
    }
    void suspend(Body& b,const Prototype& d,const Station& p,double lateral,double x,double dt) {
        double load=b.gross(d)/d.mass;
        double frequency=11/std::sqrt(load);
        double hunt=.007*std::sin((travel+x)*.77)*std::min(1.,speed/12);
        b.roll.follow(std::clamp(-.034*lateral*load,-.22,.22),dt,frequency);
        b.sway.follow(std::clamp(.018*lateral+hunt,-.12,.12),dt,frequency);
        b.yaw.follow(hunt+.003*lateral,dt,frequency);
        b.bounce.follow(-.047*(load-1)+.003*std::sin(x*9.66),dt,frequency*1.35);
        const double normal=9.81*std::max(.1,p.up.z);
        const double cg=1.28+.32*(1-1/load);
        const double transfer=(lateral*cg+normal*b.sway.x)/(2*wheelOffset);
        for(int j=0;j<2;++j)
            b.wheelLoad[j]=b.gross(d)/d.count*std::max(0.,normal*.5+(j?-transfer:transfer));
        bool unsafe=std::abs(transfer)>.45*normal || std::abs(lateral)>.65*normal;
        b.overload=unsafe?b.overload+dt:0;
        if(b.overload>=.18) {
            emergency=b.derailed=true;
            b.freePose=p;
            b.freeVelocity=p.tangent*(direction*speed+b.velocity)+cross(p.up,p.tangent)*b.sway.v+p.up*b.bounce.v;
            b.wheelLoad={};
        }
    }
    void couplings() {
        for(size_t i=1;i<bodies.size();++i) {
            auto& f=bodies[i-1];
            auto& b=bodies[i];
            double gap=f.shift-b.shift;
            double relative=f.velocity-b.velocity;
            Vec axis{};
            if(f.derailed || b.derailed) {
                auto a=pose(i-1),z=pose(i);
                Vec delta=a.position-z.position;
                axis=unit(delta);
                gap=length(delta)-(service.cars[i].offset-service.cars[i-1].offset);
                Vec va=f.derailed?f.freeVelocity:a.tangent*(speed*direction+f.velocity);
                Vec vz=b.derailed?b.freeVelocity:z.tangent*(speed*direction+b.velocity);
                relative=dot(va-vz,axis);
            }
            // 12 mm of draft slack, 6 mm of free buffer travel.
            double stroke=gap-std::clamp(gap,-.006,.012);
            double tension=3.2e6*stroke+1.65e5*relative;
            b.drawForce=tension;
            b.compression=std::max(0.,-stroke);
            f.force-=tension*direction;
            b.force+=tension*direction;
            if(f.derailed) f.reaction=f.reaction-axis*tension;
            if(b.derailed) b.reaction=b.reaction+axis*tension;
        }
    }
    void ballistic(Body& b,double m,double s,double dt) {
        auto& p=b.freePose;
        b.freeVelocity=b.freeVelocity+(b.reaction*(1/m)-Vec{0,0,9.81})*dt;
        p.position=p.position+b.freeVelocity*dt;
        // The resolved formation is available even when its terrain tile is gone.
        auto ground=path.at(s);
        double depth=dot(ground.position-p.position,ground.up)-world::routes::headAboveBed;
        b.grounded=depth>=0;
        if(!b.grounded) return;
        p.position=p.position+ground.up*depth;
        double inward=dot(b.freeVelocity,ground.up);
        if(inward<0) b.freeVelocity=b.freeVelocity-ground.up*inward;
        double v=length(b.freeVelocity);
        b.freeVelocity=b.freeVelocity*std::max(0.,1-3.1*dt/std::max(v,1e-6));
        p.up=unit(p.up+(ground.up-p.up)*std::min(1.,dt*8));
        Vec tangent=p.tangent;
        if(v>.5) tangent=tangent+(unit(b.freeVelocity)*direction-tangent)*std::min(1.,dt*2);
        p.tangent=unit(tangent-p.up*dot(p.up,tangent));
    }
    void dynamics(double dt) {
        if(dt>1./120+1e-10) {
            int steps=int(std::ceil(dt*120));
            for(int j=0;j<steps;++j) dynamics(dt/steps);
            return;
        }
        brakes(dt);
        double mass=0,force=0;
        for(size_t i=0;i<bodies.size();++i) {
            auto& b=bodies[i];
            auto& car=service.cars[i];
            auto& d=spec(car.type);
            const double m=b.gross(d);
            const double x=position(i),k=curvature(x);
            auto p=path.at(x);
            b.reaction={};
            if(!b.derailed) suspend(b,d,p,speed*speed*k+9.81*cross(p.up,p.tangent).z,x,dt);
            b.force=-m*drag(speed,p.tangent.z*direction,k)-b.brake*d.mass*std::min(.89,grip*9.81);
            if(b.derailed) b.force=b.grounded?-3.1*m:0;
            if(car.type==Type::tank && !emergency) {
                b.force+=effort();
                const double excess=cylinderForce()-effort();
                b.slip+=(std::min(6.,excess/10500)-b.slip)*std::min(1.,dt*6);
            }
            force+=b.force;
            mass+=m;
            ++bodySteps;
        }
        const double a=force/mass;
        couplings();
        for(size_t i=0;i<bodies.size();++i) {
            auto& b=bodies[i];
            const auto& d=spec(service.cars[i].type);
            double ax=b.force/b.gross(d);
            if(b.derailed) {
                ballistic(b,b.gross(d),position(i),dt);
                auto p=path.at(position(i));
                b.velocity=dot(b.freeVelocity,p.tangent)-speed*direction;
            } else b.velocity+=direction*(ax-a)*dt;
            b.shift+=dt*b.velocity;
            b.pitch.follow(std::clamp(-.009*direction*ax,-.12,.12),dt);
            b.spin+=((speed+b.slip)*direction+b.velocity)*dt/d.radius;
        }
        speed=std::max(0.,speed+dt*a);
    }
    bool settled() const {
        return speed==0 && std::ranges::all_of(bodies,[](const Body& b) {
            return !b.derailed || (b.grounded && length(b.freeVelocity)<.04);
        });
    }
    bool recover(bool clear) {
        if(!clear || !emergency || !settled() || centre<service.length*.5 ||
           path.metres-centre<service.length*.5) return false;
        for(auto& b:bodies) {
            auto payload=b.payload,phase=b.spin;
            b=Body{};
            b.payload=payload;
            b.spin=phase;
            b.brake=b.pipe=1;
        }
        emergency=false;
        return true;
    }
    void step(double dt,double utc,Detail level) {
        clock+=dt;
        detail=level;
        if(level!=Detail::near && !waiting && speed>0) {
            // Fixed-cost screening at the front, centre and tail. A limit
            // excursion needs the same wheel-load solve as nearby stock.
            for(double s:{lead(),centre,tail()}) {
                auto p=path.at(s);
                double lateral=speed*speed*curvature(s)+9.81*cross(p.up,p.tangent).z;
                if(std::abs(lateral)>3.8) {level=Detail::near;break;}
            }
        }
        if(emergency) level=Detail::near;
        if(level==Detail::near && unseenTravel!=0) {
            for(size_t i=0;i<bodies.size();++i) bodies[i].spin+=unseenTravel/spec(service.cars[i].type).radius;
            unseenTravel=0;
        }
        if(terminated || (emergency && settled())) return;
        if(waiting) {
            if(clock>=dwell && utc>=departure() && !emergency) {
                if(stop+direction<0 || stop+direction>=int(markers.size())) {
                    if(!service.reverse) {terminated=true;return;}
                    direction=-direction;
                    if(direction>0) {
                        auto intervals=std::floor((utc-epoch-service.stops.front().departure)/service.repeat);
                        epoch+=std::max(1.,intervals)*service.repeat;
                    }
                }
                stop+=direction;
                waiting=false;
            } else {
                boiler.advance(0,0,dt);
                return;
            }
        }
        control(dt);
        const double previous=speed;
        if(level==Detail::near) dynamics(dt);
        else {
            auto p=path.at(centre);
            const double a=(effort()*service.driven/spec(Type::tank).mass-brakeDemand*std::min(.89,9.81*grip)*service.mass)
                /(service.mass+payloadMass)-drag(speed,direction*p.tangent.z,curvature(centre));
            speed=std::max(0.,speed+dt*a);
            if(level==Detail::point) ++pointSteps;
            else ++farSteps;
        }
        double remaining=emergency?path.metres:std::max(0.,direction*(markers[stop]-centre));
        double run=std::min({(previous+speed)*.5*dt,remaining,std::max(0.,authority)});
        if(run>=authority) speed=0;
        centre+=direction*run;
        travel+=direction*run;
        if(level!=Detail::near) unseenTravel+=direction*run;
        authority-=run;
        if(remaining-run<.035 && authority>=0 && !emergency) {
            waiting=true;
            speed=0;
            dwell=clock+service.stops[stop].dwell;
            ++arrivals;
        }
    }
};
}
