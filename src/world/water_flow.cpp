#include "world/water_flow.hpp"
#include "world/terrain_cache.hpp"
#include <nlohmann/json.hpp>
#include <sstream>

namespace SimulatorSandbox {

namespace world {
bool DepthTile::readLakes(std::string_view input) {
    // The feature service may reorder fields, return null depth, or return
    // a valid JSON error/partial page. Publish both rasters atomically.
    if(input.empty() || input.size()>maxVectorBytes) return false;
    std::vector<unsigned char> depths;
    std::vector<int16_t> heights;
    int budget=16'000'000;
    try {
        const auto json=nlohmann::json::parse(input);
        if(json.contains("error") || json.value("exceededTransferLimit",false) ||
           !json.at("features").is_array()) return false;
        for(const auto& item:json.at("features")) {
            const auto& attrs=item.at("attributes");
            const auto number=[&](const char* key) {
                if(!attrs.contains(key) || attrs.at(key).is_null()) return missingElevation;
                return attrs.at(key).get<float>();
            };
            const float depth=number("Depth_avg"),height=number("Elevation");
            const bool hasDepth=depth>0 && depth<=2000,hasLevel=height>=-500 && height<=6500;
            if(!hasDepth && !hasLevel) continue;
            const auto& rings=item.at("geometry").at("rings");
            if(!rings.is_array() || rings.empty()) return false;
            std::vector<mvt::Path> paths;
            for(const auto& ring:rings) {
                if(!ring.is_array() || ring.size()<3) return false;
                auto& path=paths.emplace_back();
                for(const auto& point:ring) {
                    const double x=point.at(0).get<double>(),y=point.at(1).get<double>();
                    if(!(std::abs(x)<21'000'000 && std::abs(y)<21'000'000)) return false;
                    path.push_back({float((x-west())*side/span),float((north()-y)*side/span)});
                }
            }
            if(hasDepth) {
                if(depths.empty()) depths.resize(side*side);
                mvt::fill(depths,paths,static_cast<unsigned char>(std::max(1L,std::lround(32*std::log1p(depth)))),budget);
            }
            if(hasLevel) {
                if(heights.empty()) heights.resize(side*side,noLevel);
                mvt::fill(heights,paths,int16_t(std::lround(height)),budget);
            }
        }
    } catch(const nlohmann::json::exception&) { return false; }
      catch(const std::invalid_argument&) { return false; }
    lakes=std::move(depths);
    levels=std::move(heights);
    return true;
}

namespace {
constexpr float rad=std::numbers::pi_v<float>/180.f;

std::string url(Geodetic site,bool marine) {
    std::ostringstream query;
    query.imbue(std::locale::classic());
    query.precision(10);
    query<<(marine ? "https://marine-api.open-meteo.com/v1/marine?"
                   : "https://flood-api.open-meteo.com/v1/flood?")
         <<"latitude="<<site.latitude_deg<<"&longitude="<<site.longitude_deg
         <<(marine ? "&current=ocean_current_velocity,ocean_current_direction"
                   : "&daily=river_discharge&forecast_days=1");
    return query.str();
}

constexpr int n=MapTile::side;

// Tile coordinates are south-positive. Keep all directions east/north
// from this point on, including when traversing the antimeridian.
struct Channel {
    const MapWindow& maps;
    TileKey key;
    float x,y,cell;

    // Positive: wet. Negative: dry. Zero: no map, NOT a known bank.
    int cover(float east,float north) const {
        int i=int(std::floor(x+east)),j=int(std::floor(y-north));
        const auto* tile=mapAt(maps,key,i,j);
        if(!tile) return 0;
        return waterCoverage(maps,*tile,i+x+east-std::floor(x+east),
                             j+y-north-std::floor(y-north))>=.5f ? 1 : -1;
    }

    // Nearest directed waterway across a wet transect. Don't borrow
    // direction from the other side of a peninsula or an adjacent canal.
    const MapTile::Reach* direction(Vector2& axis,float& source) const {
        const MapTile::Reach* best=nullptr;
        const MapTile* selected=nullptr;
        float along=0;
        float limit=160.f*160.f;
        for(int dy:{-n,0,n}) for(int dx:{-n,0,n}) {
            if(x-dx < -160 || x-dx > n+160 || y-dy < -160 || y-dy > n+160) continue;
            int i=dx,j=dy;
            const auto* tile=mapAt(maps,key,i,j);
            if(!tile) continue;
            for(const auto& r:tile->reaches) {
                const float ex=r.bx-r.ax,ny=r.ay-r.by,len2=ex*ex+ny*ny;
                if(len2<1.e-8f) continue;
                const float a=r.ax+dx-x,b=y-r.ay-dy;
                const float t=std::clamp(-(a*ex+b*ny)/len2,0.f,1.f);
                const float u=a+t*ex,v=b+t*ny,dist2=u*u+v*v;
                if(dist2>=limit) continue;
                const float distance=std::sqrt(dist2);
                bool joined=true;
                for(float s=.5f;s<distance;s+=.75f)
                    if(cover(u*s/distance,v*s/distance)!=1) { joined=false; break; }
                if(!joined) continue;
                best=&r;
                selected=tile;
                along=t*std::sqrt(len2)*cell;
                limit=dist2;
                const float length=std::sqrt(len2);
                axis={ex/length,ny/length};
            }
        }
        // Trace the selected polyline back to a possible spring. Reject
        // clipped ways, continuing channels and junctions. A missing tile
        // is not evidence that the water starts here.
        if(best && !best->canal) {
            auto* first=best;
            while(!first->start && first!=selected->reaches.data() && along<500) {
                --first;
                along+=cell*std::hypot(first->bx-first->ax,first->by-first->ay);
            }
            const float a=first->ax,b=first->ay;
            if(first->start && along<500 && a>4 && b>4 && a<n-4 && b<n-4) {
                const float scale=1/std::max(.0001f,std::hypot(first->bx-a,first->by-b));
                const float u=(first->bx-a)*scale,v=(first->by-b)*scale;
                bool dry=true;
                for(int k=-2;k<=2;++k)
                    if(selected->wetness(a-2*u+k*v,b-2*v-k*u)>=.5f) dry=false;
                if(dry) source=1-along/500;
            }
        }
        return best;
    }

    float extent(float east,float north) const {
        for(float d=.5f;d<=160;d+=.5f)
            if(cover(east*d,north*d)!=1) return d-.25f;
        return 160;
    }

    Sounding centreDepth(const DepthWindow& depths,float east,float north) const {
        const float u=x+east,v=y-north;
        int i=int(std::floor(u)),j=int(std::floor(v));
        auto* tile=mapAt(maps,key,i,j);
        if(!tile) return {};
        return sounding(depths,maps,tile->key,(i+u-std::floor(u))/n,(j+v-std::floor(v))/n,cell);
    }
};
} // namespace

std::optional<FlowReading> CurrentService::decode(std::string_view input,Geodetic site,bool marine) {
    if(input.empty() || input.size()>TerrainCache::maxFlowBytes) return {};
    try {
        const auto json=nlohmann::json::parse(input);
        const Geodetic grid{json.at("latitude").get<double>(),json.at("longitude").get<double>(),0};
        if(std::abs(grid.latitude_deg)>90 || std::abs(grid.longitude_deg)>180 ||
           bearingTo(site,grid).distance_m>(marine ? 12000 : 5000)) return {};
        if(marine) {
            const auto& current=json.at("current");
            if(json.at("current_units").at("ocean_current_velocity")!="km/h") return {};
            const float speed=current.at("ocean_current_velocity").get<float>()/3.6f;
            const float degrees=current.at("ocean_current_direction").get<float>();
            if(!(speed>=0 && speed<=6 && degrees>=0 && degrees<=360)) return {};
            // Marine API gives the direction TO, unlike meteorological wind.
            return FlowReading{{speed*std::sin(degrees*rad),speed*std::cos(degrees*rad)},0};
        }
        if(json.at("daily_units").at("river_discharge")!="m\xc2\xb3/s") return {};
        const float q=json.at("daily").at("river_discharge").at(0).get<float>();
        if(q>=0 && q<=600000) return FlowReading{{},q};
    } catch(const nlohmann::json::exception&) { /* unavailable or malformed cell */ }
    return {};
}

std::optional<FlowReading> CurrentService::sample(Geodetic site,bool marine) {
    using namespace std::chrono_literals;
    if(!site.valid() || (!fetch && !disk)) return {};
    const auto now=Clock::now();
    if(pending.valid() && pending.wait_for(0s)==std::future_status::ready) {
        cache.push_front(pending.get());
        if(cache.size()>12) cache.pop_back();
    }
    std::optional<Entry> last;
    for(const auto& entry:cache) {
        if(entry.marine==marine && bearingTo(site,entry.site).distance_m<TerrainCache::flowRadius_m(marine)) {
            if(now<entry.retry) return entry.reading;
            if(entry.reading) last=entry;
            break;
        }
    }
    // One background request shared across all vehicles. A delayed response
    // stays keyed to its original site even after travel or teleportation.
    if(!pending.valid() && now>=nextRequest) {
        nextRequest=now+5s;
        try {
            pending=std::async(std::launch::async,[site,marine,download=fetch,storage=disk,last] {
                std::optional<FlowReading> value;
                std::string body;
                try {
                    if(download && download(url(site,marine),body)) value=decode(body,site,marine);
                } catch(...) {}
                if(value) {
                    // Store the verified source, never a velocity derived from
                    // a particular boat's depth, channel width or bank offset.
                    if(storage) try { storage->enqueueFlow(site,marine,std::move(body)); } catch(...) {}
                    return Entry{site,marine,value,Clock::now()+(marine ? 15min : 3h)};
                }
                // A failed refresh must neither erase a good reading nor
                // postpone the next live attempt for a full forecast period.
                if(last) return Entry{last->site,marine,last->reading,Clock::now()+1min};
                auto origin=site;
                if(storage) try {
                    const auto saved=storage->readFlow(site,marine);
                    value=decode(saved.body,site,marine);
                    if(value) origin=saved.site; // Don't migrate a sample on successive cache hits.
                } catch(...) {}
                return Entry{origin,marine,value,Clock::now()+1min};
            });
        } catch(const std::system_error&) { nextRequest=now+1min; }
    }
    return last ? last->reading : std::nullopt;
}

Vector2 waterCurrent(const MapWindow& maps,const DepthWindow& depths,Geodetic site,
                     const FlowElevation& height,Vector2 wind,CurrentService* service) {
    const auto key=tileFor(site,13);
    const auto& tile=maps[MapTile::slot(key)];
    if(!tile || tile->key!=key) return {};
    const auto uv=tileUv(key,site);
    const float cell=float(DepthTile::circumference*std::cos(site.latitude_deg*std::numbers::pi/180)
                           /(tileSide(key.zoom)*n));
    if(!(cell>0)) return {};
    const Channel river{maps,key,float(uv[0]*n),float(uv[1]*n),cell};
    if(river.cover(0,0)!=1) return {};
    // The smoothed diagonal between two stream pixels can be wet even
    // when the containing raster pixel is not. Find its nearest wet tap.
    const MapTile* wetTile=nullptr;
    int index=0;
    float nearest=2;
    for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x) {
        int i=int(river.x)+x,j=int(river.y)+y;
        const float d=std::hypot(i+.5f-river.x,j+.5f-river.y);
        if(d>=nearest) continue;
        const auto* part=mapAt(maps,key,i,j);
        if(!part || part->cover[j*n+i]!=MapTile::water) continue;
        nearest=d;
        index=j*n+i;
        wetTile=part;
    }
    if(!wetTile) return {};
    const bool sea=!wetTile->ocean.empty() && wetTile->ocean[index];
    if(sea || wetTile->flowing.empty() || !wetTile->flowing[index]) {
        if(sea && service)
            if(auto reading=service->sample(site,true)) return reading->marine_m_s;
        // A small wind-driven drift, not river runoff in a lake. Reduce
        // it in sheltered shallows with little upwind fetch.
        const float speed=std::hypot(wind.x,wind.y);
        if(!(speed>0)) return {};
        const float fetch=river.extent(-wind.x/speed,-wind.y/speed)*cell;
        const float drift=std::min(sea ? .015f : .006f,.45f/speed)*std::min(1.f,fetch/300);
        return {wind.x*drift,wind.y*drift};
    }

    Vector2 axis{};
    float source=0;
    const auto* reach=river.direction(axis,source);
    if(!reach) {
        // Polygon only: the short bank-to-bank transect is across the
        // river. Resolve the sign with the DEM below.
        float shortest=321;
        for(int i=0;i<16;++i) {
            const float a=i*std::numbers::pi_v<float>/16;
            const float x=std::cos(a),y=std::sin(a);
            const float distance=river.extent(x,y)+river.extent(-x,-y);
            if(distance<shortest) { shortest=distance; axis={-y,x}; }
        }
        if(shortest>=320) return {};
    }
    const float left=river.extent(-axis.y,axis.x),right=river.extent(axis.y,-axis.x);
    const float width=std::max(1.f,(left+right)*cell);
    const float offset=.5f*(left-right);
    const float east=-offset*axis.y,north=offset*axis.x;
    const auto bed=river.centreDepth(depths,east,north);
    const bool canal=reach && reach->canal;
    const bool stream=(reach && reach->stream) || width<12;
    const float depth=std::max(.15f,.7f*bed.meters);
    // Compare submerged points along the centre, never bank relief.
    // Prefer a long baseline: most lowland gradients are below DEM noise.
    float fall=0,run=0;
    if(height) for(float distance:{12.f,25.f,50.f,100.f,200.f,400.f}) {
        const float a=axis.x*distance/cell,b=axis.y*distance/cell;
        if(river.cover(east+a,north+b)!=1 || river.cover(east-a,north-b)!=1) break;
        const float delta=height(east*cell-a*cell,north*cell-b*cell)
                         -height(east*cell+a*cell,north*cell+b*cell);
        if(!std::isfinite(delta)) continue;
        fall=delta;
        run=2*distance;
    }
    // OSM waterways normally run downstream, but clipped or merged ways
    // may be reversed. Don't flip them for centimetres of DEM error.
    if(!reach && std::abs(fall)<.01f) return {};
    if(fall<0 && (!reach || fall<-.5f)) { axis.x=-axis.x; axis.y=-axis.y; }
    const float grade=run>0 ? std::abs(fall)/run : 0;
    // Manning's equation, SI rectangular hydraulic radius. A mapped small
    // stream with a narrow, shallow section is a headwater proxy: rougher
    // bed and steeper nominal grade, not a measured spring discharge.
    const float headwater=canal ? 0.f : std::clamp((stream ? 1.f : 0.f)+
                           (35-width)/30.f,0.f,1.f)*std::clamp(1.6f-depth,0.f,1.f);
    const float nominal=canal ? .000012f : std::lerp(.00012f,.004f,headwater);
    const float slope=std::clamp(grade>.00001f ? grade : nominal,.00001f,
                                 canal ? .0002f : std::lerp(.002f,.04f,headwater));
    const float roughness=canal ? .03f : std::lerp(.035f,.055f,headwater);
    // Close to a mapped spring a single stream pixel can overstate
    // the wetted section by metres. Blend from a small source channel
    // over the first 500 m. A reversed reach has no reliable source.
    const auto manning=[&](float w,float h) {
        const float radius=w*h/(w+2*h);
        return std::pow(radius,2.f/3)*std::sqrt(slope)/roughness;
    };
    float velocity=manning(width,depth);
    if(source>0 && headwater>0 && fall>=-.5f)
        velocity=std::lerp(velocity,manning(std::min(width,1.f),std::min(depth,.15f)),source*headwater);
    if(service && !canal) {
        if(const auto reading=service->sample(site,false)) {
            const float measured=reading->discharge_m3_s/(width*depth);
            // The ~5 km flood grid may snap to a tributary (or the main
            // river beside a brook). Reject gross cross-section mismatches.
            if(measured>=.1f*velocity && measured<=5*velocity && measured<=6)
                velocity=measured;
        }
    }
    const float bank=std::clamp(2*std::min(left,right)/(left+right),0.f,1.f);
    velocity=std::min(velocity,canal ? .8f : 5.f)*std::sqrt(bank*(2-bank));
    return {axis.x*velocity,axis.y*velocity};
}
} // namespace world

} // namespace SimulatorSandbox
