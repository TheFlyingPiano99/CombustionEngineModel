#include "railway/stations.hpp"
#include "audio/radio_http.hpp"
#include "common/paths.hpp"
#include <nlohmann/json.hpp>
#include <cstdlib>
#include <map>
#include <sstream>
#ifdef _WIN32
#include <winsqlite/winsqlite3.h>
#else
#include <sqlite3.h>
#endif

namespace SimulatorSandbox::trains {
Places parsePlaces(std::string_view json) {
    auto root=nlohmann::json::parse(json);
    if(root.contains("remark") || !root.at("elements").is_array() || root["elements"].size()>10000)
        throw std::runtime_error("Incomplete station data");
    Places out;
    std::set<std::string> seen;
    for(auto& row:root["elements"]) {
        auto& tags=row.at("tags");
        auto& centre=row.contains("center")?row.at("center"):row;
        if(!centre.contains("lat") || !centre.contains("lon")) continue;
        world::Geodetic location{centre.at("lat").get<double>(),centre.at("lon").get<double>(),0};
        std::string name=tags.value("name","");
        auto kind=tags.value("railway","");
        bool platform=kind=="platform" || tags.value("public_transport","")=="platform";
        if(!location.valid() || (!platform && name.empty()) || name.size()>192 ||
           (!platform && kind!="station" && kind!="halt" && tags.value("public_transport","")!="stop_area")) continue;
        auto id=row.at("type").get<std::string>()+"/"+std::to_string(row.at("id").get<uint64_t>());
        if(!seen.insert(id).second) continue;
        out.push_back({id,name,location,std::atoi(tags.value("layer","0").c_str()),platform});
        if(tags.value("public_transport","")=="stop_area" && row.contains("members")) {
            for(auto& child:row.at("members"))
                out.back().members.push_back(child.at("type").get<std::string>()+"/"+
                    std::to_string(child.at("ref").get<uint64_t>()));
        }
    }
    return out;
}

bool platformFits(const Path& path,double station,double trainLength) {
    const auto& net=*path.network;
    const double extent=std::max(19.,std::ceil(trainLength*.5)+4);
    if(station<extent+4 || path.metres-station<extent+4) return false;
    auto& leg=path.leg(station);
    auto& edge=net.edges[leg.edge];
    auto route=edge.route;
    auto& curve=net.curves[route];
    if(curve.source.tunnel || curve.source.bridge ||
       net.edges[path.leg(station-extent).edge].route!=route ||
       net.edges[path.leg(station+extent).edge].route!=route) return false;
    double along=edge.from+(edge.to>edge.from?1:-1)*(station-leg.start);
    for(auto& c:net.conflicts) if(c.line==route && std::abs(c.distance-along)<extent+8) return false;
    for(auto& layout:net.layouts) if(layout.fitted) for(auto& turnout:layout.legs) {
        if(turnout.route!=route) continue;
        auto d=turnout.run(along);
        if(d> -extent-4 && d<turnout.nose+extent+6) return false;
    }
    // Reserve room for the C3's 7.5 m axle chord and its 2.4 m overhang.
    // The platform edge sits at 2.10 m, allowing 1.65 m for the body and sway.
    for(double d=-extent;d<=extent;d+=2) {
        auto p=path.at(station+d);
        if(p.role!=world::routes::Role::ground) return false;
        auto a=path.at(station+d-3.75),b=path.at(station+d+3.75);
        auto mid=(a.position+b.position)*.5;
        auto axis=unit(b.position-a.position);
        for(double x:{-6.15,0.,6.15}) {
            auto q=path.at(station+d+x);
            if(std::abs(dot(mid+axis*x-q.position,cross(q.up,q.tangent)))>.40) return false;
        }
    }
    return true;
}

std::vector<Site> match(const Places& places,const world::LocalFrame& frame,const Path& path,double trainLength) {
    std::vector<Site> result;
    // Resolve relations across tile boundaries before testing track proximity.
    std::map<std::string,const Place*> unique;
    std::set<std::string> members;
    for(auto& place:places) {
        unique.try_emplace(place.id,&place);
        members.insert(place.members.begin(),place.members.end());
    }
    std::vector<const Place*> ordered;
    for(auto& [key,p]:unique)
        if(!members.contains(key) && !p->platform) ordered.push_back(p);
    std::ranges::stable_sort(ordered,[](auto a,auto b){return a->members.size()>b->members.size();});
    for(auto entry:ordered) {
        auto& place=*entry;
        auto local=frame.toLocal(place.location);
        Vec p{local.east_m,local.north_m,0};
        auto& net=*path.network;
        double distance=60,runnerUp=1e9,along=0;
        size_t route=SIZE_MAX;
        for(size_t j=0;j<net.curves.size();++j) {
            auto& line=net.curves[j];
            if(line.source.layer!=place.layer || line.source.tunnel || line.source.bridge) continue;
            double nearest=1e9,where=0;
            for(size_t i=1;i<line.stations.size();++i) {
                auto& a=line.stations[i-1];
                auto& b=line.stations[i];
                auto d=b.position-a.position,v=p-a.position;
                double t=std::clamp((d.x*v.x+d.y*v.y)/std::max(1e-9,d.x*d.x+d.y*d.y),0.,1.);
                auto diff=v-d*t;
                double gap=std::hypot(diff.x,diff.y);
                if(gap<nearest) {nearest=gap;where=std::lerp(a.distance,b.distance,t);}
            }
            if(nearest<distance) {
                runnerUp=distance;
                distance=nearest;
                route=j;
                along=where;
            } else runnerUp=std::min(runnerUp,nearest);
        }
        if(route==SIZE_MAX || runnerUp-distance<2) continue;
        for(auto leg:path.legs) {
            auto& e=net.edges[leg.edge];
            if(e.route!=route || along<std::min(e.from,e.to) || along>std::max(e.from,e.to)) continue;
            double s=leg.start+std::abs(along-e.from);
            if(!platformFits(path,s,trainLength)) continue;
            if(!std::ranges::any_of(result,[&](auto& other) {
                return other.id==place.id || std::abs(other.s-s)<trainLength+16;
            })) {
                Site site{place.id,place.name,s};
                for(auto& key:place.members) {
                    auto i=unique.find(key);
                    if(i!=unique.end() && i->second->platform && i->second->layer==place.layer)
                        site.platforms.push_back(key);
                }
                result.push_back(std::move(site));
            }
        }
    }
    std::ranges::sort(result,{},&Site::s);
    return result;
}

Places StationStream::fetch(world::TileKey tile,const std::filesystem::path& file,std::string endpoint,
                            Download get,std::stop_token token,std::time_t now,std::time_t* expires) {
    if(expires) *expires=0;
    const std::string key=endpoint+"|"+std::to_string(tile.zoom)+"/"+std::to_string(tile.x)+"/"+std::to_string(tile.y);
    constexpr size_t limit=2*1024*1024;
    sqlite3* handle=nullptr;
    auto utf=file.u8string();
    sqlite3_open(reinterpret_cast<const char*>(utf.c_str()),&handle);
    std::unique_ptr<sqlite3,decltype(&sqlite3_close)> db(handle,sqlite3_close);
    Places old;
    if(handle) {
        sqlite3_exec(handle,"CREATE TABLE IF NOT EXISTS places_v1(area TEXT PRIMARY KEY, saved INTEGER, body TEXT)",nullptr,nullptr,nullptr);
        sqlite3_stmt* q=nullptr;
        if(sqlite3_prepare_v2(handle,"SELECT body,saved FROM places_v1 WHERE area=?",-1,&q,nullptr)==SQLITE_OK) {
            std::unique_ptr<sqlite3_stmt,decltype(&sqlite3_finalize)> guard(q,sqlite3_finalize);
            sqlite3_bind_text(q,1,key.c_str(),-1,SQLITE_TRANSIENT);
            if(sqlite3_step(q)==SQLITE_ROW && size_t(sqlite3_column_bytes(q,0))<=limit) {
                try {
                    old=parsePlaces(reinterpret_cast<const char*>(sqlite3_column_text(q,0)));
                    auto saved=sqlite3_column_int64(q,1);
                    if(saved>now-86400 && saved<=now) {
                        if(expires) *expires=saved+86400;
                        return old;
                    }
                } catch(const std::exception&) {}
            }
        }
    }
    if(token.stop_requested() || !endpoint.starts_with("https://")) return old;
    auto a=world::tileCoordinate(tile,0,1),b=world::tileCoordinate(tile,1,0);
    std::ostringstream coords;
    coords.imbue(std::locale::classic());
    coords.precision(10);
    coords<<'('<<a.latitude_deg<<','<<a.longitude_deg<<','<<b.latitude_deg<<','<<b.longitude_deg<<");";
    const auto box=coords.str();
    std::string query="[out:json][timeout:12];(nwr[railway~\"^(station|halt|platform)$\"]"+box+
        "rel[public_transport=stop_area][train=yes]"+box+");out body center;";
    constexpr char digits[]="0123456789ABCDEF";
    endpoint+="?data=";
    for(unsigned char c:query) {endpoint+='%';endpoint+=digits[c>>4];endpoint+=digits[c&15];}
    std::string body;
    if(!get(endpoint,body,token) || token.stop_requested() || body.size()>limit) return old;
    Places validated;
    try {validated=parsePlaces(body);} catch(const std::exception&) {return old;}
    sqlite3_stmt* q=nullptr;
    if(handle && sqlite3_prepare_v2(handle,"INSERT OR REPLACE INTO places_v1 VALUES(?,?,?)",-1,&q,nullptr)==SQLITE_OK) {
        sqlite3_bind_text(q,1,key.c_str(),-1,SQLITE_TRANSIENT);
        sqlite3_bind_int64(q,2,now);
        sqlite3_bind_text(q,3,body.c_str(),-1,SQLITE_TRANSIENT);
        sqlite3_step(q);
        sqlite3_finalize(q);
    }
    if(expires) *expires=now+86400;
    return validated;
}

void StationStream::request(world::Geodetic origin) {
    auto now=Clock::now();
    if(busy || now<retry) return;
    auto tile=world::tileFor(origin,12);
    auto previous=latest.load();
    if(previous && previous->tile==tile && previous->expires>std::time(nullptr)) return;
    auto configured=std::getenv("ENGINE_RAILWAY_OVERPASS");
    std::string endpoint=configured?configured:"https://overpass-api.de/api/interpreter";
    retry=now+std::chrono::minutes(2);
    busy=true;
    thread=std::jthread([this,tile,endpoint](std::stop_token stop) {
        try {
            auto dir=paths::cache();
            std::error_code ec;
            std::filesystem::create_directories(dir,ec);
            std::time_t expires=0;
            auto data=fetch(tile,dir/"railway.sqlite",endpoint,[](auto& url,auto& out,auto token) {
                return workshop_radio::downloadLimited(url,out,2*1024*1024,token);
            },stop,std::time(nullptr),&expires);
            if(!stop.stop_requested()) latest.store(std::make_shared<Result>(tile,std::move(data),expires));
        } catch(const std::exception&) {}
        busy=false;
    });
}
}
