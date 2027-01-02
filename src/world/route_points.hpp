#pragma once
#include "world/route_contacts.hpp"

namespace SimulatorSandbox::world::routes {
// Distances along each outgoing rail, independent of the orientation of its source.
struct SwitchLeg {
    size_t route;
    double tip,dir,side;
    double heel=0,nose=0,wing=0,taper=0;
    double distance(double run) const {return tip+dir*run;}
    double run(double s) const {return dir*(s-tip);}
    int face() const {return side>0?1:0;}
    bool blade(double s) const {return run(s)>=0 && run(s)<heel;}
    bool slot(double s) const {return run(s)>=wing && run(s)<nose;}
};
struct SwitchLayout {
    static constexpr double throwMetres=.135,flangeway=.048;
    std::array<SwitchLeg,2> legs{};
    bool fitted=false;

    // Solve the meeting of the two actual running faces. A centreline
    // intersection gives the toe, not the location of the frog.
    SwitchLayout(const Turnout& sw,std::span<const Curve> curves) {
        const auto& main=curves[sw.through];
        const auto& branch=curves[sw.branch];
        auto a=main.at(sw.throughDistance);
        double start=sw.atStart?0:branch.length(),bd=sw.atStart?1:-1;
        double md=dot(branch.at(start).tangent,a.tangent)*bd>=0?1:-1;
        double limit=std::min({branch.length(),md>0?main.length()-sw.throughDistance:sw.throughDistance,100.});
        double lateral=0,s=0;
        for(;s<limit;s+=.25) {
            auto p=main.at(sw.throughDistance+md*s);
            lateral=dot(branch.at(start+bd*s).position-p.position,cross(p.up,p.tangent));
            if(std::abs(lateral)>=trackGauge) break;
        }
        if(s>=limit) return;
        const double side=lateral>0?1:-1;
        legs[0]={sw.through,sw.throughDistance,md,side};
        legs[1]={sw.branch,start,bd,-side*md*bd};
        auto face=[&](SwitchLeg l,double run) {
            auto p=curves[l.route].at(l.distance(run));
            p.position=p.position+cross(p.up,p.tangent)*(l.side*.5*trackGauge);
            p.tangent=p.tangent*l.dir;
            return p;
        };
        double u=s,v=s;
        for(int i=0;i<12;++i) {
            auto p=face(legs[0],u),q=face(legs[1],v);
            double det=cross(p.tangent,q.tangent).z;
            if(std::abs(det)<.01) return;
            Vec delta=q.position-p.position;
            if(std::hypot(delta.x,delta.y)<.0001) {
                double sine=length(cross(p.tangent,q.tangent));
                double gap=(flangeway+railHeadWidth*std::abs(dot(p.tangent,q.tangent)))/sine;
                if(std::min(u,v)<=gap+1) return;
                legs[0].nose=u;
                legs[1].nose=v;
                for(auto& leg:legs) {
                    leg.wing=leg.nose-gap;
                    // Half the included angle gives each route the width on
                    // its own side of the common nose bisector.
                    leg.taper=railHeadWidth*(1+dot(p.tangent,q.tangent))/sine;
                    leg.heel=std::min(6.,leg.wing*.58);
                }
                fitted=true;
                return;
            }
            u+=cross(delta,q.tangent).z/det;
            v+=cross(delta,p.tangent).z/det;
            if(std::min(u,v)<0 || u>limit || v>limit) return;
        }
    }
};
}
