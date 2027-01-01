#include "delivery/routes.hpp"
#include "world/chart.hpp"

namespace SimulatorSandbox {

namespace delivery {
using Roads=traffic::Roads;
Access nearest(const Roads& roads,Vec3 p,float radius) {
    Vector2 here{p.x,p.y};
    Access best;
    float limit=radius*radius;
    roads.segments.visit(here,radius+12,[&](Roads::Segment seg) {
        const auto& lane=roads.lanes[seg.lane];
        auto i=seg.index;
        const auto a=lane.samples[i-1],b=lane.samples[i];
        const float span=lane.along[i]-lane.along[i-1];
        if(span<=0) return;
        const float t=std::clamp(Vector2DotProduct(Vector2Subtract(here,a.p),Vector2Subtract(b.p,a.p))/(span*span),0.f,1.f);
        const float dz=p.z-std::lerp(a.z,b.z,t);
        if(std::isfinite(p.z) && std::abs(dz)>3.f) return;
        const float cost=Vector2DistanceSqr(here,Vector2Lerp(a.p,b.p,t))+(std::isfinite(p.z)?dz*dz:0.f);
        if(cost<limit) {
            limit=cost;
            best={seg.lane,lane.along[i-1]+t*span};
        }
    });
    return best;
}
static traffic::Sample at(const Roads::Lane& l,float s) {
    auto i=std::upper_bound(l.along.begin(),l.along.end(),s)-l.along.begin();
    if(i==0) return l.samples.front();
    if(size_t(i)==l.along.size()) return l.samples.back();
    auto a=l.samples[i-1],b=l.samples[i];
    float t=(s-l.along[i-1])/(l.along[i]-l.along[i-1]);
    return {Vector2Lerp(a.p,b.p,t),std::lerp(a.z,b.z,t)};
}
// Distances to lane entrances. One bounded search answers all locality
// checks for a board. Starting at the end of a partial lane also permits
// legal re-entry when a destination is behind the point of departure.
namespace {
struct RoadSearch {
    Access start;
    std::vector<float> distance;
    std::vector<int> previous;

    RoadSearch(const Roads& roads,Access from,int target=-1,float limit=INFINITY)
        : start(from),distance(roads.lanes.size(),INFINITY),previous(roads.lanes.size(),-1) {
        if(from.lane<0 || size_t(from.lane)>=roads.links.size()) return;
        using Item=std::pair<float,int>;
        std::priority_queue<Item,std::vector<Item>,std::greater<>> queue;
        auto expand=[&](int i,float base,int parent) {
            if(base>limit) return;
            for(auto link:roads.links[i]) {
                // Use the same offset lane and turn curves as the printed
                // route, including the two different radii on a bend.
                float cost=base+Roads::turn(roads.lanes[i],roads.lanes[link.lane]);
                if(cost>=distance[link.lane] || cost>limit) continue;
                distance[link.lane]=cost;
                previous[link.lane]=parent;
                queue.emplace(cost,link.lane);
            }
        };
        expand(from.lane,roads.lanes[from.lane].length-from.distance,-1);
        while(!queue.empty()) {
            auto [cost,i]=queue.top();
            queue.pop();
            if(cost!=distance[i]) continue;
            if(i==target) break;
            expand(i,cost+roads.lanes[i].length,i);
        }
    }

    float metres(Access to) const {
        if(to.lane<0 || size_t(to.lane)>=distance.size()) return INFINITY;
        if(start.lane==to.lane && start.distance<=to.distance) return to.distance-start.distance;
        return distance[to.lane]+to.distance;
    }
};
}
traffic::Route shortest(const Roads& r,Access from,Access to) {
    if(from.lane<0 || to.lane<0 || size_t(from.lane)>=r.links.size() || size_t(to.lane)>=r.links.size()) return {};
    std::vector<int> path{from.lane};
    if(from.lane!=to.lane || to.distance<from.distance) {
        RoadSearch search(r,from,to.lane);
        if(!std::isfinite(search.metres(to))) return {};
        for(int i=to.lane;i>=0;i=search.previous[i]) path.push_back(i);
        std::reverse(path.begin()+1,path.end());
    }
    traffic::Route result;
    for(size_t i=0;i<path.size();++i) {
        const auto& l=r.lanes[path[i]];
        if(i) Roads::turn(r.lanes[path[i-1]],l,&result);
        float start=i?0:from.distance,end=i+1==path.size()?to.distance:l.length;
        result.add(at(l,start));
        for(size_t j=0;j<l.along.size();++j)
            if(l.along[j]>start && l.along[j]<end) result.add(l.samples[j]);
        result.add(at(l,end));
    }
    return result;
}
world::Geodetic District::geographic(Vec3 p) const {
    return world::FloatingOrigin::fromEcef(frame.toEcef(world::LocalPosition{p.x,p.y,p.z+datum-float(frame.origin().height_m)}));
}
Vec3 District::local(world::Geodetic g) const {
    const auto p=frame.toLocal(g);
    return {p.east_m,p.north_m,p.up_m-datum+float(frame.origin().height_m)};
}
bool District::same(const District& d) const {
    return roads==d.roads && hangar==d.hangar && frame.origin().latitude_deg==d.frame.origin().latitude_deg &&
        frame.origin().longitude_deg==d.frame.origin().longitude_deg && datum==d.datum;
}
void Planning::run(const Catalogue& book,bool offers) {
    line.clear();
    if(!district.roads) return;
    auto& roads=*district.roads;
    if(tracking && next.jobs.contains(tracking)) {
        const auto& o=next.jobs.at(tracking);
        phase=o.crate;
        const auto dest=district.local(next.client(o).home.site);
        auto route=shortest(roads,nearest(roads,origin,std::isfinite(origin.z)?30.f:500.f),nearest(roads,dest));
        for(auto p:route.points) line.push_back(district.geographic({p.p.x,p.p.y,p.z}));
    }
    if(!offers || roads.lanes.empty()) return;
    std::array<bool,slots> taken{};
    std::set<std::string> seen=next.completed;
    for(auto& [id,o]:next.jobs) {
        if(o.hangar==district.hangar) taken[o.slot]=true;
        seen.insert(o.key());
    }
    if(std::ranges::all_of(taken,std::identity{})) return;
    auto start=nearest(roads,{0,0,NAN},500);
    if(start.lane<0) return;
    std::mt19937 rng(next.seed+unsigned(next.next)+district.hangar);
    struct Place {Vec3 location; float angle;};
    std::vector<Place> places;
    std::vector<Id> locals;
    const RoadSearch access(roads,start,-1,book.range);
    const auto eligible=[&](Access road) {
        float metres=access.metres(road);
        return metres>0 && metres<=book.range;
    };
    for(auto& [id,r]:next.residents) if(r.home.city==district.city && book.trades.contains(r.trade)) {
        auto road=nearest(roads,district.local(r.home.site));
        if(eligible(road)) locals.push_back(id);
    }
    // Spend the bounded set of attempts on reachable lanes. The access lane
    // can be driven forward even when no path leads back to its entrance.
    std::vector<int> candidates;
    for(int i=0;i<int(roads.lanes.size());++i)
        if(roads.lanes[i].length>=24 && (i==start.lane || eligible({i,10})))
            candidates.push_back(i);
    for(int tries=0;!candidates.empty() && tries<400 && places.size()<24;++tries) {
        int i=candidates[rng()%candidates.size()];
        const auto& l=roads.lanes[i];
        float s=10+(l.length-20)*float(rng()%1000)/1000;
        if(!eligible({i,s})) continue;
        auto p=at(l,s),a=at(l,s-5),b=at(l,s+5);
        if(Vector2Length(p.p)>book.range || Vector2Length(p.p)<35 ||
           Vector2Distance(a.p,b.p)<9.8f || std::abs(a.z-b.z)>.65f) continue;
        Vec3 loc{p.p.x,p.p.y,p.z};
        if(std::ranges::any_of(locals,[&](auto id){return length(loc-district.local(next.residents.at(id).home.site))<15;})) continue;
        if(std::ranges::any_of(places,[&](auto& q){return length(loc-q.location)<15;})) continue;
        bool blocked=false;
        if(district.obstacles) district.obstacles->visit(p.p,40,[&](auto& o){
            const auto v=planar_contact::deepest(std::span(&o,1),{0,4.5f,2.f},p.p,
                Vector2Normalize(Vector2Subtract(b.p,a.p)),p.z,p.z+3);
            blocked|=v.depth>0;
        });
        if(!blocked) places.push_back({loc,std::atan2(b.p.y-a.p.y,b.p.x-a.p.x)});
    }
    if(places.size()<2 && locals.size()<2) return;
    // Resolve only the source tiles touched by new homes. Chart labels
    // are optional, and the same street can cross a Mercator tile edge.
    std::map<const world::MapTile*,world::chart::Data> names;
    auto street=[&](world::Geodetic site) {
        std::string name;
        float limit=12*12;
        for(auto& tile:charts) {
            if(world::tileFor(site,tile->key.zoom)!=tile->key || !tile->routeBytes) continue;
            auto [it,first]=names.try_emplace(tile.get());
            if(first) it->second=world::chart::decode(*tile->routeBytes);
            if(!it->second) continue;
            auto uv=world::tileUv(tile->key,site);
            Vector2 point{float(uv[0]*512),float(uv[1]*512)};
            float scale=std::ldexp(40075017.f/512,-tile->key.zoom)*std::cos(float(site.latitude_deg)*DEG2RAD);
            for(auto& f:it->second->features) if(f.streetLabel && !f.name.empty()) {
                for(auto& path:f.paths) for(size_t i=1;i<path.size();++i) {
                    Vector2 a{path[i-1].x,path[i-1].y},b{path[i].x,path[i].y};
                    auto v=Vector2Subtract(b,a);
                    float t=Vector2DotProduct(Vector2Subtract(point,a),v)/std::max(.00001f,Vector2LengthSqr(v));
                    float cost=scale*scale*Vector2DistanceSqr(point,Vector2Lerp(a,b,std::clamp(t,0.f,1.f)));
                    if(cost<limit) {limit=cost;name=f.name;}
                }
            }
        }
        return name;
    };
    const auto add=[&](const Place& place) {
        Stop stop{district.geographic(place.location),place.angle,{},district.district,district.city,
                  book.groups.at("countries").at(district.hangar)};
        if(auto label=street(stop.site);!label.empty()) stop.street=std::to_string(1+rng()%180)+" "+label;
        Resident* other=locals.empty()?nullptr:&next.residents.at(locals[rng()%locals.size()]);
        auto r=book.generate(next,stop,rng,other && rng()%4==0?other:nullptr);
        if(other && !other->partner && r.family!=other->family && other->last!=r.last && other->woman!=r.woman && rng()%3==0) {
            other->partner=r.id;
            r.partner=other->id;
        }
        locals.push_back(r.id);
        next.residents.emplace(r.id,std::move(r));
    };
    for(auto& p:places) if(locals.size()<24) add(p);
    for(unsigned slot=0;slot<slots;++slot) if(!taken[slot]) {
        for(int tries=0;tries<48;++tries) {
            if(tries==24 && !places.empty()) add(places[rng()%places.size()]);
            const auto& a=next.residents.at(locals[rng()%locals.size()]);
            auto receiver=locals[rng()%locals.size()];
            if(a.partner && rng()%4==0 && std::ranges::find(locals,a.partner)!=locals.end()) receiver=a.partner;
            const auto& b=next.residents.at(receiver);
            auto x=district.local(a.home.site),y=district.local(b.home.site);
            if(length(x-y)<15) continue;
            auto o=book.parcel(a,b,rng,rng()%2);
            if(seen.contains(o.key())) continue;
            o.metres=shortest(roads,nearest(roads,x),nearest(roads,y)).length();
            if(o.metres<=0) continue;
            o.id=next.next++;
            o.pay=quote(o.metres,a.rate);
            o.slot=slot;
            o.hangar=district.hangar;
            seen.insert(o.key());
            next.jobs.emplace(o.id,std::move(o));
            break;
        }
    }
}
}

} // namespace SimulatorSandbox
