// Sign instances reuse the eight-float scenery stream. The low 24 bits
// of each payload word hold four stencil glyphs. Small positive exponents
// keep all four floats finite, including for entirely blank labels.
namespace traffic {
using Sign=world::MapTile::TrafficSign;
struct Rules {
    int city=50,rural=90,motorway=130;
    bool left=false,miles=false,us=false;
};
// Regional fallback for unsigned map features, not surveyed restrictions.
// Prefer a tile's maxspeed. Never infer a limit for an open Autobahn.
inline Rules rules(world::Geodetic site) {
    const auto lat=site.latitude_deg,lon=site.longitude_deg;
    const auto in=[&](double s,double n,double w,double e){return lat>=s && lat<=n && lon>=w && lon<=e;};
    if(in(24,49,-125,-66) || in(51,72,-170,-130) || in(18,23,-161,-154)) return {25,55,65,false,true,true};
    if(in(49.8,59,-6,1.9)) return {in(51.35,53.42,-5.5,-3.1)?20:30,60,70,true,true};
    if(in(50,56,-11,-6)) return {50,80,120,true};
    if(in(1.1,1.5,103.55,104.1)) return {50,70,90,true};
    if(in(50.7,53.6,3.3,7.2)) return {50,80,100};
    if(in(47.3,55,6,15)) return {50,100,0};
    if(in(41,51.2,-5.3,8.2)) return {50,80,130};
    if(in(30,46,129,146)) return {40,60,100,true};
    if(in(-48,-10,112,180)) return {50,100,100,true};
    if(in(7,32,68,91) || in(-35,-22,16,33) || in(-11,7,95,141)) return {50,80,100,true};
    return {};
}

inline unsigned glyph(unsigned cp) {
    if(cp>='0' && cp<='9') return cp-'0'+1;
    if(cp>='a' && cp<='z') cp-=32;
    if(cp>='A' && cp<='Z') return cp-'A'+11;
    if(cp=='-') return 37;
    if(cp=='\'') return 38;
    if(cp=='.') return 39;
    // Hungarian short, long and double-acute forms and common Latin names.
    constexpr std::u32string_view lower=U"áéíóöőúüűäàèìòùâêîôûçñãå";
    constexpr std::u32string_view upper=U"ÁÉÍÓÖŐÚÜŰÄÀÈÌÒÙÂÊÎÔÛÇÑÃÅ";
    const auto i=std::min(lower.find(cp),upper.find(cp));
    return i==lower.npos ? 0u : unsigned(i)+40;
}

inline Vector4 payload(Sign::Kind kind,std::string_view text) {
    unsigned words[4]{},n=0;
    for(size_t i=0;i<text.size() && n<16;) {
        unsigned cp=static_cast<unsigned char>(text[i++]);
        if(cp>=128) {
            int more=cp<224 ? 1 : cp<240 ? 2 : 3;
            cp&=127u>>(more+1);
            while(more-- && i<text.size()) cp=cp*64+(text[i++]&63);
        }
        words[n/4]|=glyph(cp)<<(6*(n%4));
        ++n;
    }
    if(!text.empty() && !(words[0]|words[1]|words[2]|words[3])) return {}; // unsupported script
    const auto pack=[](unsigned w,unsigned meta){return std::bit_cast<float>(w|((meta+1)<<24));};
    return {pack(words[0],unsigned(kind)),pack(words[1],n),pack(words[2],0),pack(words[3],0)};
}
} // namespace traffic

namespace {
bool routeAt(const world::MapTile&,Vector2,float=0,bool* =nullptr,float=0,bool=false);

void trafficModels(Mesh& post,Mesh& card) {
    constexpr Vector4 oak{.38f,.21f,.095f,-23},jade{.055f,.225f,.21f,-23},
                      brassCap{.79f,.50f,.17f,-23},ivory{.93f,.84f,.63f,-23};
    tube(post,{0,0,-.28f},{0,0,2.50f},.062f,.044f,oak,true,8);
    tube(post,{0,0,-.16f},{0,0,.49f},.105f,.084f,jade,true,8);
    for(float h:{.49f,.65f,1.55f,2.45f})
        tube(post,{0,0,h},{0,0,h+.047f},.068f,.068f,h<1 ? ivory : brassCap,true,8);
    tube(post,{0,0,2.49f},{0,0,2.59f},.086f,.013f,brassCap,true,8);
    // Two enamel faces with a weathered metal reverse. Distant posts
    // and plates share one cutout; its shader keeps the viewing side.
    for(float face:{1.f,-1.f})
        quad(post,{-face,-.07f*face,-1},{face,-.07f*face,-1},{face,-.07f*face,1},{-face,-.07f*face,1},
             {face,0,0,-24});
    quad(card,{-1,0,-1},{1,0,-1},{1,0,1},{-1,0,1},{0,0,0,-25});
}
}

void EngineScene::buildSigns() {
    using namespace traffic;
    roadSigns.clear();
    struct Place {Vector2 p; std::string_view name; float radius;};
    std::vector<Place> places;
    const auto local=[&](world::Geodetic geo) {
        const auto v=terrainFrame().toLocal(geo);
        return Vector2{float(v.east_m),float(v.north_m)};
    };
    const auto position=[&](world::TileKey key,world::MapTile::Point p) {
        // Vector tiles carry a buffer. Clamping external labels to the
        // edge can put an unrelated village right at the town entrance.
        const double u=p.x/world::MapTile::side,v=p.y/world::MapTile::side;
        const int x=int(std::floor(u)),y=int(std::floor(v)),n=world::tileSide(key.zoom);
        key.x=((key.x+x)%n+n)%n;
        key.y=std::clamp(key.y+y,0,n-1);
        return local(world::tileCoordinate(key,u-x,v-y));
    };
    for(const auto& map:mapWindow) if(map) for(const auto& s:map->places) {
        const auto p=position(map->key,s.centre);
        if(std::ranges::none_of(places,[&](const Place& a){return a.name==s.name && Vector2DistanceSqr(a.p,p)<4;}))
            places.push_back({p,s.name,s.radius});
    }
    // A major city's label may only be present in a coarser tile.
    const auto town=[&](Vector2 p) {
        float best=1e9f;
        std::string_view label;
        for(const auto& s:places) {
            const float distance=Vector2DistanceSqr(p,s.p);
            if(distance<best && distance<s.radius*s.radius) { label=s.name; best=distance; }
        }
        if(label.empty()) for(const auto& dock:world::workshopLocations) {
            const auto v=terrainFrame().toLocal(dock.coordinate);
            if(std::abs(v.up_m)>300 || std::hypot(p.x-v.east_m,p.y-v.north_m)>7500) continue;
            const std::string_view name=dock.name;
            return name.substr(0,name.find(" /"));
        }
        return label;
    };
    // Give town speed changes precedence over repeaters. Check neighbouring
    // buckets too: the two copies of a node may straddle a cell boundary.
    const float radius=localRadius/unitsPerMeter+400;
    const Vector2 origin{observer.x/unitsPerMeter,observer.y/unitsPerMeter};
    std::multimap<std::tuple<int,int,int>,Vector2> occupied;
    for(int pass=0;pass<3;++pass) for(const auto& map:mapWindow) {
        if(!map || map->signs.empty() || map->transport.empty()) continue;
        const auto policy=rules(world::tileCenter(map->key));
        const auto east=Vector2Normalize(Vector2Subtract(position(map->key,{512,256}),position(map->key,{0,256})));
        const float scale=std::bit_cast<float>(map->transport[world::mvt::Routes::header-2]);
        for(const auto& s:map->signs) {
            const bool speeds=s.kind==Sign::speed;
            if(pass!=(speeds ? s.boundarySpeed ? 1 : 2 : 0)) continue;
            const auto c=s.centre;
            const auto p=position(map->key,c);
            if(Vector2DistanceSqr(p,origin)>radius*radius) continue;
            const Vector2 d{east.x*s.travel.x+east.y*s.travel.y,east.y*s.travel.x-east.x*s.travel.y};
            const auto side=Vector2Scale({d.y,-d.x},policy.left ? -1.f : 1.f);
            const float yaw=std::atan2(-d.x,d.y);
            auto type=s.kind;
            std::string number;
            std::string_view text;
            if(type==Sign::enter || type==Sign::exit) {
                text=town(p);
                if(text.empty()) continue;
            } else if(speeds) {
                int limit=s.motorway ? policy.motorway : s.builtUp ? policy.city : policy.rural;
                if(s.limit) {
                    const float factor=(s.limit<0)==policy.miles ? 1.f : policy.miles ? .621371f : 1.609344f;
                    limit=int(std::round(std::abs(s.limit)*factor));
                }
                if(!limit) continue;
                if(policy.us) type=Sign::usSpeed;
                number=std::to_string(limit);
                text=number;
            } else if(type==Sign::stop) text="STOP";
            const auto data=payload(type,text);
            const bool plaque=type==Sign::enter || type==Sign::exit;
            if(!data.x) continue;
            const int count=int(std::bit_cast<unsigned>(data.y)>>24)-1;
            const float hw=plaque ? .17f+.12f*std::max(count,4) : .54f;
            const float offset=.5f*s.width+hw+.68f;
            const auto foot=Vector2Add(p,Vector2Scale(side,offset));
            // In tile coordinates y points south. Reject centreline
            // extrapolations off bends, and posts in a neighbouring lane.
            const float across=(policy.left ? -offset : offset)/scale;
            const Vector2 verge{c.x-s.travel.y*across,c.y+s.travel.x*across};
            if(!routeAt(*map,{c.x,c.y},.1f,nullptr) || routeAt(*map,verge,.3f,nullptr)) continue;
            const float spacing=speeds ? (s.limit ? 85.f : 240.f) : plaque ? 65.f : 6.f;
            const int direction=int(std::round(yaw*4/PI)+8)&7;
            const int group=direction+8*int(type)+64*s.limit;
            const int x=int(std::floor(foot.x/spacing)),y=int(std::floor(foot.y/spacing));
            bool duplicate=false;
            for(int i=x-1;i<=x+1 && !duplicate;++i) for(int j=y-1;j<=y+1;++j) {
                auto [it,end]=occupied.equal_range({i,j,group});
                for(;it!=end;++it) if(Vector2DistanceSqr(foot,it->second)<spacing*spacing) duplicate=true;
            }
            if(duplicate || mappedWater(foot.x,foot.y)!=false) continue;
            const auto base=meters(foot.x,foot.y,0);
            const float height=terrainHeightAt(base);
            // Do not put an approach sign in the air or in a ditch.
            if(std::abs(height-terrainHeightAt(meters(p.x,p.y,0)))>1.6f*unitsPerMeter) continue;
            occupied.emplace(std::tuple{x,y,group},foot);
            roadSigns.push_back({{base.x,base.y,height,yaw},data});
        }
    }
}

void EngineScene::selectSigns(Vector3 eye,const view_settings::Scenery& ranges) {
    const float detailed=ranges.transition(160)*unitsPerMeter;
    const float reach=std::min(localRadius,std::max(detailed,1800*ranges.quality*unitsPerMeter));
    for(const auto& item:roadSigns) {
        const auto p=item.positionAngle;
        const float d=Vector3DistanceSqr(eye,{p.x,p.y,p.z});
        if(d<reach*reach) batches[d<detailed*detailed ? signPost : signCard].push_back(item);
    }
}
