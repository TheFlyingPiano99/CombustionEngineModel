#include "railway/runtime.hpp"
#include "railway/models.hpp"
#include "railway/motion.hpp"
#include "render/route_steel.hpp"
#include "workshop/scene_units.hpp"
#include "common/paths.hpp"
#include "ui/typeface.hpp"
#include <fstream>

namespace SimulatorSandbox::trains {
namespace {
constexpr float scale=test_stand::unitsPerMeter;
Vector3 vector(Vec v) {return {float(v.x),float(v.y),float(v.z)};}
struct Frame {
    Vec p,x,y,z;
    explicit Frame(Station s):p(s.position),x(s.tangent),y(cross(s.up,s.tangent)),z(s.up) {}
    Vec local(double a,double b,double c) const {return p+x*a+y*b+z*c;}
    Frame moved(double a,double b,double c) const {
        auto r=*this;
        r.p=local(a,b,c);
        return r;
    }
    void turn(Vec& a,Vec& b,double angle) {
        auto old=a;
        a=old*std::cos(angle)+b*std::sin(angle);
        b=b*std::cos(angle)-old*std::sin(angle);
    }
};
Station axleSeat(const Train& t,size_t i,int a) {
    auto& car=t.service.cars[i];
    double offset=(car.reversed?-1:1)*spec(car.type).axle[a];
    if(!t.bodies[i].derailed) return t.path.at(t.position(i)+offset);
    auto seat=t.bodies[i].freePose;
    seat.position=seat.position+seat.tangent*offset;
    return seat;
}
Frame carBody(const Train& t,size_t i,Frame body) {
    auto& b=t.bodies[i];
    auto& d=spec(t.service.cars[i].type);
    auto origin=axleSeat(t,i,0);
    auto last=axleSeat(t,i,d.count-1);
    body.x=unit(last.position-origin.position);
    body.y=unit(cross(body.z,body.x));
    body.z=cross(body.x,body.y);
    body.p=origin.position-body.x*d.axle[0]+body.z*b.bounce.x+body.y*b.sway.x;
    body.turn(body.x,body.y,b.yaw.x);
    body.turn(body.x,body.z,b.pitch.x);
    body.turn(body.y,body.z,b.roll.x);
    return body;
}
struct Painter {
    std::vector<SceneVertex>& out;
    void part(const fbx::Model& model,std::string_view tag,const Frame& f,double stretch=1) {
        for(auto v:model.require(tag)) {
            const auto p=v.position,n=v.normal;
            v.position=vector(f.local(p.x*stretch,p.y,p.z)*scale);
            v.normal=vector(f.x*n.x+f.y*n.y+f.z*n.z);
            out.push_back(v);
        }
    }
    void rod(const fbx::Model& model,std::string_view tag,Vec a,Vec b,Frame f) {
        f.p=a;
        f.x=unit(b-a);
        f.z=std::abs(dot(f.x,f.y))>.99?unit(cross(f.x,f.z)):unit(cross(f.x,f.y));
        f.y=cross(f.z,f.x);
        part(model,tag,f,length(b-a));
    }
    void blades(const Network& net,size_t index,double fraction) {
        route_draw::Details mesh;
        route_draw::blades(mesh,net.curves,net.layouts[index],fraction);
        for(auto& part:mesh.parts) {
            Vector4 paint=part.kind==route_draw::Kind::steel?Vector4{.57f,.56f,.54f,-.85f}:
                                                           Vector4{.35f,.24f,.18f,-.35f};
            auto face=[&](Vec a,Vec b,Vec c,Vec d) {
                auto normal=vector(unit(cross(b-a,c-a)));
                for(auto p:{a,b,c,a,c,d}) out.push_back({vector(p*scale),normal,paint});
            };
            auto& t=part.top;
            auto& b=part.bottom;
            face(t[0],t[1],t[2],t[3]);
            for(int i=0;i<4;++i) {
                int j=(i+1)%4;
                face(t[i],b[i],b[j],t[j]);
            }
        }
    }
    std::pair<Vec,Vec> turnout(const Network& net,size_t i,double fraction,Frame f) {
        const auto& m=fbx::asset("rail-station");
        blades(net,i,fraction);
        double side=net.layouts[i].fitted?net.layouts[i].legs[0].side:1;
        part(m,"TieBar",f.moved(0,side*world::routes::SwitchLayout::throwMetres*(.5-fraction),-.1));
        f=f.moved(0,2.5,-.21);
        part(m,"Post",f);
        auto lever=f.moved(0,0,.2);
        lever.turn(lever.z,lever.x,1.15*(2*fraction-1));
        part(m,"Lever",lever);
        auto target=f.moved(0,0,1.08);
        target.turn(target.x,target.y,fraction*PI/2);
        part(m,"Target",target);
        return {lever.p,lever.local(0,0,.78)};
    }
    void sign(const Frame& f,const std::string& name) {
        static const auto font=[]{
            std::ifstream file(paths::resources()/"assets/map/NotoSans-SemiBold.ttf",std::ios::binary);
            std::vector<unsigned char> data(std::istreambuf_iterator<char>(file),{});
            return workshop_ui::Typeface(data,24);
        }();
        int width=font.layout(name,[](auto...){});
        const double step=std::min(.026,3.54/std::max(1,width));
        font.layout(name,[&](int left,int top,const auto& g) {
            for(int y=0;y<g.height;++y) for(int x=0;x<g.width;) {
                if(g.mask[y*g.width+x]<100) {++x;continue;}
                int first=x++;
                while(x<g.width && g.mask[y*g.width+x]>=100) ++x;
                double a=(left+first-width*.5)*step,b=a+(x-first)*step;
                double c=2.34+(12-top-y)*step;
                for(int i:{0,1,2,2,3,0}) {
                    auto p=f.local(i==1||i==2?b:a,-.076,c-(i<2?step:0));
                    out.push_back({vector(p*scale),vector(f.y*(-1)),{1,.96f,.78f,.15f}});
                }
            }
        });
    }
    // The building stays vertical. The apron absorbs the grade, cant and
    // curvature difference between its foundation and the platform edge.
    Station station(const Train& t,const Simulation::Input& in,double s,const std::string& name) {
        const auto& m=fbx::asset("rail-station");
        auto building=t.path.at(s);
        building.up={0,0,1};
        building.tangent=unit(Vec{building.tangent.x,building.tangent.y,0});
        Vec away=cross(building.up,building.tangent);
        double lateral=6.1;
        const int half=std::max(19,int(std::ceil(t.service.length*.5))+4);
        std::vector<Frame> grid;
        grid.reserve(2*half+1);
        for(int j=-half;j<=half;++j) {
            grid.emplace_back(t.path.at(s+j));
            if(std::abs(j)<=11) lateral=std::max(lateral,dot(grid.back().local(0,6.1,.54)-building.position,away));
        }
        building.position=building.position+away*(lateral+3.6)+building.up*.54;
        Frame site(building);
        part(m,"Station",site);
        auto fit=[&](std::string_view tag,double x,double height) {
            auto& mesh=m.require(tag);
            for(size_t i=0;i<mesh.size();++i) {
                // Remove only complete internal end faces. Keeping two
                // coplanar caps here creates dark seams on a curved berth.
                if(tag=="Platform" && i%3==0) {
                    float face=mesh[i].position.x;
                    if(std::abs(face)==.5f && mesh[i+1].position.x==face &&
                       mesh[i+2].position.x==face && std::abs(x+face)<half) {
                        i+=2;
                        continue;
                    }
                }
                auto v=mesh[i];
                auto p=v.position,n=v.normal;
                double d=x+p.x;
                int j=std::clamp(int(std::floor(d)),-half,half-1);
                const auto& a=grid[j+half];
                const auto& b=grid[j+half+1];
                auto u=d-j;
                auto start=a.local(0,4.1+p.y,height+p.z),end=b.local(0,4.1+p.y,height+p.z);
                v.position=vector((start+(end-start)*u)*scale);
                v.normal=vector(unit((a.x*n.x+a.y*n.y+a.z*n.z)*(1-u)+(b.x*n.x+b.y*n.y+b.z*n.z)*u));
                out.push_back(v);
            }
        };
        for(int j=-half;j<half;++j) fit("Platform",j+.5,0);
        for(int j:{-10,-5,5,10}) fit("Canopy",j,.54);
        for(int j=-11;j<11;++j) for(auto v:m.require("Apron")) {
            auto p=v.position,n=v.normal;
            auto& a=grid[j+half+(p.x>0)];
            auto edge=a.local(0,6.1,.54+p.z);
            auto wall=site.local(j+.5+p.x,-2.69,p.z-.008);
            v.position=vector((edge+(wall-edge)*p.y)*scale);
            v.normal=vector(site.x*n.x+site.y*n.y+site.z*n.z);
            out.push_back(v);
        }
        for(int end:{-1,1}) {
            auto first=out.size();
            part(m,"PlatformLamp",Frame(t.path.at(s+end*(half-1))).moved(0,3.38,.54));
            for(size_t j=first;j<out.size();++j)
                if(out[j].material.w>0) out[j].material.w=in.lights?.95f:0;
        }
        auto board=Frame(t.path.at(s-15.2)).moved(0,3.38,.54);
        part(m,"Sign",board);
        sign(board,name);
        return building;
    }
    void clock(const fbx::Model& m,const Station& s,double utc) {
        for(double dir:{-1.,1.}) {
            Frame face(s);
            face.x=face.x*dir;
            face.y=face.y*dir;
            for(bool hour:{false,true}) {
                auto hand=face.moved(0,hour?-3.541:-3.563,7.77);
                double period=hour?43200.:3600.;
                hand.turn(hand.z,hand.x,2*std::numbers::pi*std::fmod(utc,period)/period);
                part(m,hour?"ClockHour":"ClockMinute",hand);
            }
        }
    }
    void stock(const Train& t,const Simulation::Input& in,Simulation::Visual& frame) {
        // A long consist can fill an upload slot. Spend it on complete
        // vehicles, nearest first, and use the atlas for the remainder.
        double close=in.close;
        if(in.upload) {
            std::vector<std::pair<double,size_t>> candidates;
            for(size_t i=0;i<t.bodies.size();++i) {
                double distance=length(t.pose(i).position-in.eye);
                if(distance<=close) candidates.emplace_back(distance,i);
            }
            std::ranges::sort(candidates);
            size_t used=out.size()+16000; // room for end lamps, stack and five vents
            for(auto [distance,i]:candidates) {
                const auto& d=spec(t.service.cars[i].type);
                const auto& asset=fbx::asset(d.model);
                used+=asset.require("Body").size()+asset.require("Link").size();
                for(int j=0;j<d.count;++j)
                    used+=asset.require("Axle").size()+2*asset.require(j==3?"Pony":"Wheel").size();
                if(d.count==4)
                    used+=2*(4*asset.require("Rod").size()+8*asset.require("Valve").size()+
                            asset.require("Piston").size()+asset.require("Crosshead").size());
                if(used>Upload::stride/sizeof(SceneVertex)) {
                    close=std::nextafter(distance,-1.);
                    break;
                }
            }
        }
        Vec end;
        for(size_t i=0;i<t.bodies.size();++i) {
            const auto& b=t.bodies[i];
            const auto& car=t.service.cars[i];
            const auto& d=spec(car.type);
            const auto& m=fbx::asset(d.model);
            double dir=car.reversed?-1:1;
            Frame f(t.pose(i));
            Vec front=f.local(d.length*.5-.15,0,bufferHeight);
            if(i && length(f.p-in.eye)<=close) rod(m,"Link",front,end,f);
            end=f.local(-d.length*.5+.15,0,bufferHeight);
            if(length(f.p-in.eye)>in.reach+d.length) continue;
            f.x=f.x*dir;f.y=f.y*dir;
            if(length(f.p-in.eye)>close) {
                frame.cards.push_back({f.p,float(std::atan2(f.x.y,f.x.x)),car.type});
                continue;
            }
            auto support=[&](int a) {return axleSeat(t,i,a);};
            auto body=carBody(t,i,f);
            part(m,"Body",body);

            const double phase=(b.spin+t.unseenTravel/d.radius)*dir;
            for(int a=0;a<d.count;++a) {
                double r=d.wheelRadius(a);
                Frame axle(support(a));
                axle.x=axle.x*dir;axle.y=axle.y*dir;
                axle.p=axle.p+axle.z*r;
                part(m,"Axle",axle);
                for(double side:{-1.,1.}) {
                    auto w=axle.moved(0,side*wheelOffset,0);
                    auto angle=car.type==Type::tank && a<3 ?
                        t93::Motion(phase,side).wheelAngle(side) : -phase*d.radius/r;
                    w.turn(w.x,w.z,angle);
                    w.x=w.x*side;w.y=w.y*side;
                    part(m,a==3?"Pony":"Wheel",w);
                }
            }
            if(car.type==Type::tank) for(double side:{-1.,1.}) {
                t93::Motion drive(phase,side);
                auto pin=[&](int axle,double depth) {
                    Frame hub(support(axle));
                    return hub.local(dir*drive.dx,dir*side*depth,d.radius+drive.dz);
                };
                for(int j=0;j<2;++j) rod(m,"Rod",pin(j,.905),pin(j+1,.905),f);
                const double y=side*1.077;
                auto crank=pin(1,1.015);
                auto delta=crank-body.local(0,y,d.radius);
                double x=dot(delta,body.x)+t93::Motion::slide(dot(delta,body.y),dot(delta,body.z));
                auto crosshead=body.moved(x,y,d.radius);
                part(m,"Crosshead",crosshead);
                rod(m,"Rod",pin(1,.96),crank,f);
                rod(m,"Rod",crank,crosshead.p,f);
                rod(m,"Piston",crosshead.p,body.local(2.07,y,d.radius),body);
                // Return crank, eccentric rod, rocking expansion link and combination lever.
                double offset=side*1.152;
                auto eccentric=body.local(d.axle[1]-drive.dz*.49,offset,d.radius+drive.dx*.49);
                auto pivot=body.local(.045,offset,1.176);
                auto rocker=body.moved(.045,offset,1.176);
                rocker.turn(rocker.x,rocker.z,-drive.dz*1.04);
                auto foot=rocker.local(0,0,-.335),head=rocker.local(0,0,.196);
                auto top=body.local(1.307+drive.dz*.14,offset,1.312);
                auto heel=body.local(1.308+(x-.85)*.45,offset,.593);
                rod(m,"Valve",crank,eccentric,body);
                rod(m,"Valve",eccentric,foot,body);
                rod(m,"Valve",foot,head,body);
                rod(m,"Valve",pivot,body.local(.045,side*.95,1.176),body);
                rod(m,"Valve",head,top,body);
                rod(m,"Valve",top,heel,body);
                rod(m,"Valve",heel,crosshead.p,body);
                rod(m,"Valve",top+(heel-top)*.22,body.local(1.892,offset,1.154),body);
            }
        }
        for(int dir:{-1,1}) {
            size_t index=dir>0?0:t.bodies.size()-1;
            auto lamp=Frame(t.pose(index)).moved(dir*(spec(t.service.cars[index].type).length*.5-.60),0,0);
            lamp.x=lamp.x*dir;lamp.y=lamp.y*dir;
            if(length(lamp.p-in.eye)>in.close) continue;
            const auto& car=dir==1?t.service.cars.front():t.service.cars.back();
            for(double y:{-.76,.76}) {
                auto first=out.size();
                part(fbx::asset(spec(car.type).model),"Lamp",lamp.moved(0,y,1.57));
                for(size_t j=first;j<out.size();++j) {
                    auto& lens=out[j].material;
                    if(lens.w<=0) continue;
                    if(dir==t.direction) lens.w=in.lights?1.f:0.f;
                    else lens={.84f,.024f,.008f,in.lights?.88f:0.f};
                }
            }
        }
    }
};
}
// Both the physics receipt and the matching visual sample use the same axle chord.
std::vector<delivery::Deck> Simulation::decks(const Input& in) const {
    std::vector<delivery::Deck> result;
    if(!train || train->select(in.eye,in.close,in.reach)!=Train::Detail::near) return result;
    auto& t=*train;
    for(size_t i=0;i<t.bodies.size();++i) {
        auto& car=t.service.cars[i];
        auto boxes=wagonBoxes(car.type);
        if(boxes.empty()) continue;
        Frame f(t.pose(i));
        if(length(f.p-in.eye)>in.close) continue;
        auto& b=t.bodies[i];
        auto body=carBody(t,i,f);
        auto xyz=[](Vec v){return delivery::Vec3{float(v.x),float(v.y),float(v.z)};};
        auto q=linearalgebra::fromTo({1,0,0},xyz(body.x));
        auto tilt=linearalgebra::fromTo(q*delivery::Vec3{0,0,1},xyz(body.z));
        const double speed=t.speed*t.direction+b.velocity;
        auto velocity=f.x*speed+f.y*(car.reversed?-b.sway.v:b.sway.v)+f.z*b.bounce.v;
        if(b.derailed) velocity=b.freeVelocity;
        auto angular=body.z*((b.derailed?0:speed*t.curvature(t.position(i)))+b.yaw.v)
                    +body.x*b.roll.v-body.y*b.pitch.v;
        delivery::Motion motion{xyz(body.p),xyz(velocity),xyz(angular),tilt*q};
        result.push_back({wagonId(t.service.id,car.id),motion,boxes});
    }
    return result;
}
std::shared_ptr<Simulation::Visual> Simulation::draw(const Input& in) {
    auto output=std::make_shared<Visual>();
    output->revision=in.revision;
    output->tick=clockTick;
    if(!train && !last) return output;
    if(train) {
        auto& t=*train;
        output->detail=t.select(in.eye,in.close,in.reach);
        output->bodySteps=t.bodySteps;
        output->pointSteps=t.pointSteps;
        output->farSteps=t.farSteps;
        output->centre=t.centre;
        output->decks=decks(in);
    }
    try {
        auto& vertices=in.upload?moving:output->vertices;
        vertices.clear();
        Painter draw{vertices};
        const auto& network=train?train->path.network:last;
        const auto& net=*network;
        auto frame=[&](size_t i) {
            const auto& sw=net.points[i];
            return Frame(net.curves[sw.through].at(sw.throughDistance));
        };
        // Keep seated points with the platforms. A moving linkage stays in
        // the per-frame slice for the full throw, including a stalled throw.
        std::vector<std::pair<size_t,bool>> seated;
        for(auto& [i,point]:switches) {
            if(i>=net.points.size()) continue;
            auto f=frame(i);
            if(length(f.p-in.eye)>in.reach) continue;
            if(in.upload && point.fraction==double(point.reverse)) seated.emplace_back(i,point.reverse);
            else output->levers.push_back(draw.turnout(net,i,point.fraction,f));
        }
        std::vector<std::pair<double,std::string>> visible;
        if(train) {
            auto& t=*train;
            auto include=[&](double s,const std::string& name) {
                if(length(t.path.at(s).position-in.eye)<=in.reach+std::max(60.,t.service.length*.5))
                    visible.emplace_back(s,name);
            };
            eachStation(t,include);
        }
        if(scenery.network.lock()!=network || scenery.lights!=in.lights ||
           scenery.visible!=visible || scenery.seated!=seated) {
            auto batch=std::make_shared<Batch>();
            Painter builder{*batch};
            StationBatch next{network,std::move(visible),in.lights,batch};
            next.seated=std::move(seated);
            for(auto& [s,name]:next.visible) {
                size_t start=batch->size();
                auto site=builder.station(*train,in,s,name);
                if(batch->size()*sizeof(SceneVertex)>Upload::stationBytes) {
                    batch->resize(start);
                    break;
                }
                next.buildings.push_back(site);
            }
            for(auto [i,reverse]:next.seated) {
                size_t start=batch->size();
                auto lever=builder.turnout(net,i,reverse,frame(i));
                if(batch->size()*sizeof(SceneVertex)>Upload::stationBytes) {
                    batch->resize(start);
                    break;
                }
                next.levers.push_back(lever);
            }
            scenery=std::move(next);
        }
        // Distant trains integrate at 20 Hz. Reuse an identical pose and
        // its upload until the next step. A moving lever always draws live.
        const bool far=in.upload && output->detail==Train::Detail::far && output->levers.empty();
        if(far && clockTick-scenery.farTick<6 && std::abs(in.utc-scenery.farUtc)<.05 &&
           in.reach==scenery.farReach && length(in.eye-scenery.farEye)<1.) {
            if(auto lastFrame=scenery.farFrame.lock();
               lastFrame && lastFrame->revision==in.revision && lastFrame->slice &&
               lastFrame->slice->owner==in.upload && lastFrame->farSteps==output->farSteps &&
               lastFrame->bodySteps==output->bodySteps && lastFrame->centre==output->centre) {
                output->slice=lastFrame->slice;
                output->cards=lastFrame->cards;
                output->levers=lastFrame->levers;
                output->lampOwner=lastFrame->lampOwner;
                output->lamp=lastFrame->lamp;
                output->direction=lastFrame->direction;
                output->light=lastFrame->light;
                scenery.farFrame=output;
                return output;
            }
        }
        scenery.farFrame.reset();
        const auto& fixed=scenery.mesh;
        if(!in.upload) vertices.insert(vertices.begin(),fixed->begin(),fixed->end());
        output->levers.insert(output->levers.end(),scenery.levers.begin(),scenery.levers.end());
        // Overflow uses the original moving path without clipping a switch.
        for(size_t j=scenery.levers.size();j<scenery.seated.size();++j) {
            auto [i,reverse]=scenery.seated[j];
            output->levers.push_back(draw.turnout(net,i,reverse,frame(i)));
        }
        if(train) for(auto& site:scenery.buildings)
            draw.clock(fbx::asset("rail-station"),site,in.utc+train->service.utcOffset);
        if(train && output->detail!=Train::Detail::point) {
            auto& t=*train;
            draw.stock(t,in,*output);
            size_t front=t.direction>0?0:t.bodies.size()-1;
            auto p=t.pose(front);
            output->lamp=p.position+p.up*1.57+p.tangent*(t.direction*spec(t.service.cars[front].type).length*.5);
            output->direction=p.tangent*t.direction-p.up*.08;
            output->lampOwner=t.service.id;
            output->light=in.lights;
            auto append=[&](const clouds::Cloud& plume,const clouds::Source& source,bool reduced) {
                plume.mesh(source,reduced,surface);
                for(auto i:surface.indices) {
                    auto& v=surface.vertices[i];
                    auto c=v.colour;
                    vertices.push_back({Vector3Scale(v.position,scale),v.normal,{c.x,c.y,c.z,.16f}});
                }
            };
            append(cloud,steam,output->detail==Train::Detail::far);
            if(output->detail==Train::Detail::near)
                for(auto& vent:vents) append(vent.plume,vent.source,true);
        }
        if(in.upload && (!vertices.empty() || (fixed && !fixed->empty()))) {
            output->slice=in.upload->put(vertices,fixed);
            if(!output->slice) return {};
            if(far) {
                scenery.farFrame=output;
                scenery.farEye=in.eye;
                scenery.farUtc=in.utc;
                scenery.farReach=in.reach;
                scenery.farTick=clockTick;
            }
        }
    } catch(const std::exception& e) {
        error=e.what();
        if(in.upload) return {};
        output->vertices.clear();
    }
    return output;
}
}
