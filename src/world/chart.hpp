#pragma once
#include "world/map_tile.hpp"

namespace SimulatorSandbox {

namespace world::chart {
// Mercator coordinates in fractions of a world, never in global float pixels.
struct Point { double x=0,y=0; };
inline Point project(Geodetic site) {
    const auto lat=std::clamp(site.latitude_deg,-85.0511287798066,85.0511287798066);
    return {(site.longitude_deg+180.)/360.,std::clamp(.5-std::asinh(std::tan(lat*std::numbers::pi/180.))/(2*std::numbers::pi),0.,1.)};
}
struct TilePosition { TileKey key; double left,top,size; };
struct View {
    Point center;
    double zoom=12;
    int width=1280,height=800;
    double scale() const { return 512.*std::exp2(zoom); }
    Point screen(Point p) const {
        return {width*.5+std::remainder(p.x-center.x,1.)*scale(),height*.5+(p.y-center.y)*scale()};
    }
    void move(double dx,double dy) {
        center.x-=dx/scale();
        center.x-=std::floor(center.x);
        center.y=std::clamp(center.y-dy/scale(),0.,1.);
    }
    void zoomAt(double change, double x,double y) {
        const double before=scale();
        zoom=std::clamp(zoom+change,0.,18.);
        const auto factor=1.-scale()/before;
        move((x-width*.5)*factor,(y-height*.5)*factor);
    }
    // Draw the two halves of edge tiles separately when crossing 180 degrees.
    std::vector<TilePosition> tiles() const {
        const int z=std::min(14,int(zoom)), n=tileSide(z);
        const double size=scale()/n, cx=center.x*n, cy=center.y*n;
        const double rx=std::min(width*.5/size,n*.5), ry=height*.5/size;
        std::vector<TilePosition> result;
        for (int y=std::max(0,int(std::floor(cy-ry)));y<std::min(double(n),cy+ry);++y)
            for (int x=int(std::floor(cx-rx));x<cx+rx;++x)
                result.push_back({{z,(x%n+n)%n,y},width*.5+(x-cx)*size,height*.5+(y-cy)*size,size});
        const auto distance=[&](auto t){return std::hypot(t.left+size*.5-width*.5,t.top+size*.5-height*.5);};
        std::ranges::sort(result,{},distance);
        return result;
    }
};

enum class Ink { none, meadow, forest, park, water, apron, building, river, railway, street, highway, taxiway, runway, border };
struct Feature {
    Ink ink=Ink::none;
    int type=0,admin=0,minZoom=20,priority=0;
    bool waterLabel=false;
    std::string name;
    std::vector<mvt::Path> paths;
    bool streetLabel=false;
};
struct Tile { std::vector<Feature> features; };
using Data=std::shared_ptr<const Tile>;

// Administrative levels vary by country. Use the same scale bands for
// place names and their supplied boundary lines, not invented point buffers.
inline int boundaryZoom(int admin) {
    return admin<=2 ? 0 : admin<=4 ? 5 : admin<=8 ? 9 : 11;
}
inline int labelZoom(const mvt::Feature& f) {
    const auto k=f.kind;
    if (f.layer=="place") {
        if (k=="continent") return 20;
        if (k=="country") return 0;
        if (k=="state" || k=="province") return 5;
        if (k=="city") return f.rank<=3 ? 5 : 6;
        if (k=="county") return boundaryZoom(6);
        if (k=="region") return 7;
        if (k=="town" || k=="island") return 8;
        if (k=="village" || k=="municipality" || k=="district") return 10;
        if (k=="suburb" || k=="borough") return 11;
        return 12;
    }
    if (f.layer=="boundary") return std::max(5,boundaryZoom(f.admin));
    if (f.layer=="water_name") return k=="ocean" || k=="sea" ? 5 : 7;
    if (f.layer=="waterway") return k=="river" ? 7 : 12;
    if (f.layer=="mountain_peak") return f.rank<=3 ? 7 : 10;
    if (f.layer=="park" || (f.layer=="landuse" && k=="park")) return 8;
    if (f.layer=="aerodrome_label") return 10;
    if (f.layer=="aeroway") return k=="runway" ? 11 : (k=="taxiway" || k=="taxilane") ? 14 : 16;
    if (f.layer=="transportation_name")
        return k=="motorway" || k=="trunk" ? 9 : k=="primary" || k=="secondary" ? 11 : 13;
    if (f.layer=="poi") return k=="park" ? 12 : 15;
    if (f.layer=="housenumber") return 17;
    return 20;
}
inline Ink ink(const mvt::Feature& f) {
    const auto k=f.kind;
    if (f.layer=="boundary" && f.admin>0) return Ink::border;
    if (f.layer=="park" || (f.layer=="landuse" && k=="park")) return Ink::park;
    if (f.layer=="water") return Ink::water;
    if (f.layer=="waterway") return Ink::river;
    if (f.layer=="building") return Ink::building;
    if (f.layer=="aeroway") {
        if(k=="runway") return Ink::runway;
        if(k=="taxiway" || k=="taxilane") return Ink::taxiway;
        if(k=="apron") return Ink::apron;
    }
    if (f.layer=="transportation") {
        if (k=="rail" || k=="minor_rail" || k=="transit") return Ink::railway;
        if (k=="motorway" || k=="trunk" || k=="primary" || k=="secondary") return Ink::highway;
        return Ink::street;
    }
    if (f.layer=="landuse" || f.layer=="landcover") {
        if (k=="wood" || k=="forest" || k=="orchard") return Ink::forest;
        if (k=="park" || k=="garden" || k=="grass" || k=="meadow" || k=="recreation_ground") return Ink::meadow;
    }
    return Ink::none;
}
inline std::string label(const mvt::Feature& f) {
    // Prefer local spelling for Latin, Greek and Cyrillic. For other scripts
    // use the provider's transliteration or English name in the bundled font.
    for (auto name:{f.local,f.latin,f.english,f.ref}) {
        if (name.empty() || name.size()>192) continue;
        bool supported=true;
        for (std::size_t i=0;i<name.size();) {
            unsigned c=static_cast<unsigned char>(name[i++]);
            if (c>=128) {
                if (c<194 || c>=240) {supported=false;break;}
                int remaining=c<224 ? 1:2;
                c&=remaining==1 ? 31:15;
                while (remaining--) {
                    if (i>=name.size() || (name[i]&192)!=128) {supported=false;break;}
                    c=c*64+(name[i++]&63);
                }
            }
            if (c<32 || (c>0x52f && (c<0x1e00 || c>0x1eff) && (c<0x2013 || c>0x201d))) {
                supported=false; break;
            }
        }
        if (supported) return std::string(name);
    }
    return {};
}

inline Data decode(std::string_view bytes) {
    if (bytes.empty() || bytes.size()>2*1024*1024) return {};
    try {
        auto tile=std::make_shared<Tile>();
        int budget=600000;
        bool valid=false;
        mvt::Reader{bytes}.fields([&](int id,std::string_view data,std::uint64_t){
            if (id!=3) return;
            valid=true;
            mvt::visitLayer({data},[](auto){return true;},[&](const mvt::Feature& f){
                Feature item;
                item.type=f.type;
                item.ink=ink(f);
                item.admin=f.admin;
                item.minZoom=labelZoom(f);
                item.streetLabel=f.layer=="transportation_name";
                item.waterLabel=f.layer=="waterway" || f.layer=="water_name";
                if (item.minZoom<=18) item.name=label(f);
                if(f.layer=="aerodrome_label" && !f.icao.empty() && f.icao.size()<=6)
                    item.name=std::string(f.icao)+(item.name.empty() ? "" : " "+item.name);
                if ((item.ink==Ink::none && item.name.empty()) || f.type<1 || f.type>3) return;
                item.priority=item.minZoom*10000+f.rank;
                item.paths=mvt::readPaths(f.geometry,f.extent,budget);
                if (!item.paths.empty()) tile->features.push_back(std::move(item));
            });
        });
        std::stable_sort(tile->features.begin(),tile->features.end(),[](auto& a,auto& b){return a.ink<b.ink;});
        return valid ? tile : Data{};
    } catch (const std::exception&) { return {}; }
}
} // namespace world::chart

} // namespace SimulatorSandbox
