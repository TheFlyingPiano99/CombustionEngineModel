#pragma once
#include "world/world_clock.hpp"
#include <array>
#include <charconv>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <vector>

namespace SimulatorSandbox {

namespace world::stars {
// Hoffleit & Warren, Bright Star Catalogue, 5th rev. ed., CDS V/50.
// Use the original FK5 positions, not server-precessed coordinates.
inline constexpr char url[]=
    "https://vizier.cfa.harvard.edu/viz-bin/asu-tsv?-source=V/50/catalog"
    "&-out=HR,RAJ2000,DEJ2000,Vmag,B-V,pmRA,pmDE&-out.max=10000&-out.form=Decimal&-sort=HR";

struct Star {
    int hr;
    double ra,dec; // radians, J2000 axes
    float magnitude,bv;
};

inline std::vector<Star> parseCatalog(std::string_view text,RealTimeClock::TimePoint time) {
    using namespace std::chrono;
    constexpr double rad=std::numbers::pi/180.;
    const double years=(duration<double>(time.time_since_epoch()).count()/86400.-10957.5)/365.25;
    std::array<bool,9111> seen{};
    std::vector<Star> stars;
    stars.reserve(9096);
    const auto take=[](std::string_view& s,char delimiter) {
        const auto n=s.find(delimiter);
        const auto value=s.substr(0,n);
        s=n==s.npos ? std::string_view{} : s.substr(n+1);
        return value;
    };
    const auto number=[](std::string_view s,auto& value) {
        const auto i=s.find_first_not_of(" \r");
        if(i==s.npos) return false;
        const auto end=s.data()+s.find_last_not_of(" \r")+1;
        const auto result=std::from_chars(s.data()+i,end,value);
        return result.ec==std::errc{} && result.ptr==end && std::isfinite(value);
    };
    while(!text.empty()) {
        auto row=take(text,'\n');
        Star star{};
        if(!number(take(row,'\t'),star.hr) || star.hr<1 || star.hr>9110 || seen[star.hr]) continue;
        auto ra=take(row,'\t'),dec=take(row,'\t');
        if(dec.empty() || (dec.front()!='+' && dec.front()!='-')) continue;
        const int sign=dec.front()=='-' ? -1 : 1;
        dec.remove_prefix(1);
        double h,m,s,d,a,b;
        if(!number(take(ra,' '),h) || !number(take(ra,' '),m) || !number(ra,s) ||
           !number(take(dec,' '),d) || !number(take(dec,' '),a) || !number(dec,b) ||
           !number(take(row,'\t'),star.magnitude) || star.magnitude < -2 || star.magnitude>10 ||
           h<0 || h>=24 || m<0 || m>=60 || s<0 || s>=60 || d<0 || d>90 ||
           a<0 || a>=60 || b<0 || b>=60) continue;
        if(!number(take(row,'\t'),star.bv)) star.bv=.45f;
        double east=0,north=0;
        if(!number(take(row,'\t'),east) || std::abs(east)>15) east=0;
        if(!number(take(row,'\t'),north) || std::abs(north)>15) north=0;
        // Proper motion in the tangent plane (pmRA includes cos(dec)).
        const double latitude=sign*rad*(d+a/60.+b/3600.);
        const double step=years*rad/3600.;
        const double x=std::cos(latitude)-step*north*std::sin(latitude);
        star.ra=15*rad*(h+m/60.+s/3600.)+std::atan2(east*step,x);
        star.dec=std::atan2(std::sin(latitude)+step*north*std::cos(latitude),std::hypot(x,east*step));
        seen[star.hr]=true;
        stars.push_back(star);
    }
    return stars;
}

inline std::vector<Star> load(std::string_view response,const std::filesystem::path& fallback,
                              RealTimeClock::TimePoint time) {
    auto stars=parseCatalog(response,time);
    if(stars.size()==9096) return stars;
    std::ifstream file(fallback);
    auto backup=parseCatalog(std::string(std::istreambuf_iterator<char>{file},{}),time);
    if(backup.size()!=9096) throw std::runtime_error("Incomplete Yale star catalogue");
    return backup;
}

// Approximate display colours along the stellar B-V locus, in linear RGB.
inline std::array<float,3> color(float bv) {
    constexpr std::array<float,6> stops{-.32f,0,.4f,.65f,1.15f,1.85f};
    constexpr float rgb[][3]={{.39f,.55f,1},{.65f,.76f,1},{.94f,.95f,1},
                              {1,.91f,.80f},{1,.67f,.40f},{1,.39f,.16f}};
    size_t i=1;
    while(i+1<stops.size() && bv>stops[i]) ++i;
    const float f=std::clamp((bv-stops[i-1])/(stops[i]-stops[i-1]),0.f,1.f);
    std::array<float,3> c;
    for(int k=0;k<3;++k) c[k]=std::lerp(rgb[i-1][k],rgb[i][k],f);
    return c;
}

struct Panorama {
    static constexpr int width=8192,height=width/2;
    std::vector<std::uint32_t> pixels;
    explicit Panorama(const std::vector<Star>& stars):pixels(width*height,0xff000000u) {
        constexpr double scale=height/std::numbers::pi;
        for(auto star:stars) {
            const double x=width*.5-star.ra*scale-.5,y=height*.5-star.dec*scale-.5;
            const auto rgb=color(star.bv);
            // Compress the magnitude range before filtering. The Gaussian
            // footprint is angular, not a row of dots near the celestial pole.
            const float light=std::pow(10.f,.24f*(2.1f-star.magnitude));
            const float sigma=.73f+.11f*std::max(0.f,4.f-star.magnitude);
            const int r=int(std::ceil(5*sigma));
            const double aspect=std::max(.0001,std::cos(star.dec));
            const int rx=std::min(width/2,int(std::ceil(r/aspect)));
            for(int j=std::max(0,int(y)-r);j<=std::min(height-1,int(y)+r);++j)
                for(int i=int(x)-rx;i<int(x)+rx+1;++i) {
                    const double dx=(i-x)*aspect,dy=j-y;
                    const float t=float((dx*dx+dy*dy)/(sigma*sigma));
                    if(t>25) continue;
                    const float flux=light*(std::exp(-.5f*t)+.028f*std::exp(-.14f*t));
                    auto& pixel=pixels[j*width+(i&(width-1))];
                    for(int k=0;k<3;++k) {
                        auto& channel=reinterpret_cast<unsigned char*>(&pixel)[k];
                        const float old=channel/255.f;
                        channel=static_cast<unsigned char>(255*std::sqrt(std::min(1.f,old*old+flux*rgb[k]))+.5f);
                    }
                }
        }
    }
};
}

} // namespace SimulatorSandbox
