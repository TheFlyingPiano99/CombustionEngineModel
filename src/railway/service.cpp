#include "railway/service.hpp"
#include <pugixml.hpp>
#include <charconv>

namespace SimulatorSandbox::trains {
namespace {
template<class T> T number(pugi::xml_attribute value,T fallback) {
    if(!value) return fallback;
    std::string_view text=value.value();
    T n{};
    auto end=text.data()+text.size();
    auto parsed=std::from_chars(text.data(),end,n);
    if(parsed.ec!=std::errc{} || parsed.ptr!=end) throw std::runtime_error("Invalid "+std::string(value.name()));
    return n;
}
int departure(std::string_view text) {
    if(text.size()!=8 || text[2]!=':' || text[5]!=':') return -1;
    for(int i:{0,1,3,4,6,7}) if(text[i]<'0' || text[i]>'9') return -1;
    int result=0;
    for(int i:{0,3,6}) {
        int n=0;
        auto first=text.data()+i;
        if(std::from_chars(first,first+2,n).ptr!=first+2 || n<0 || (i && n>=60)) return -1;
        result=60*result+n;
    }
    return result;
}
}
Service Service::load(const std::filesystem::path& path) {
    pugi::xml_document doc;
    if(auto r=doc.load_file(path.c_str());!r) throw std::runtime_error(path.string()+": "+r.description());
    auto root=doc.child("service");
    if(!root || root.next_sibling("service")) throw std::runtime_error("Expected one service");
    Service s;
    std::string_view source=root.attribute("stations").as_string("demo");
    s.live=source=="live";
    if(!s.live && source!="demo") throw std::runtime_error("Unknown station source");
    s.id=number(root.attribute("id"),Id{});
    s.repeat=number(root.attribute("repeatSeconds"),0);
    s.utcOffset=number(root.attribute("offsetSeconds"),0);
    s.speed=number(root.attribute("speed"),0.);
    std::string_view terminal=root.attribute("terminal").value();
    s.reverse=terminal=="reverse";
    if(!s.id || s.id>65535 || s.repeat<1 || !(s.speed>0 && s.speed<=60) || (!s.reverse && terminal!="stop"))
        throw std::runtime_error("Invalid service parameters");
    for(auto car:root.children("stock")) {
        std::string_view model=car.attribute("model").value();
        auto it=std::ranges::find(fleet,model,&Prototype::model);
        if(it==std::end(fleet)) throw std::runtime_error("Unknown vehicle "+std::string(model));
        std::string_view facing=car.attribute("reversed").as_string("false");
        if(facing!="true" && facing!="false") throw std::runtime_error("Invalid facing");
        s.add(Type(it-fleet),facing=="true");
    }
    std::set<std::string> ids;
    for(auto stop:root.children("stop")) {
        Stop st{stop.attribute("name").value(),number(stop.attribute("fraction"),0.),
                departure(stop.attribute("departure").value()),number(stop.attribute("dwell"),-1),
                stop.attribute("station").value()};
        if(!st.station.empty() && (!s.live || !ids.insert(st.station).second))
            throw std::runtime_error("Invalid station selector");
        if(st.name.empty() || !(st.fraction>0 && st.fraction<1) || st.departure<0 || st.dwell<0 ||
           (!s.stops.empty() && (st.fraction<=s.stops.back().fraction || st.departure<s.stops.back().departure)))
            throw std::runtime_error("Invalid stop "+st.name);
        s.stops.push_back(st);
    }
    if(!s.driven || s.stops.size()<2) throw std::runtime_error("Service needs power and stops");
    if(s.stops.back().departure-s.stops.front().departure>=s.repeat)
        throw std::runtime_error("Timetable exceeds its repeat period");
    return s;
}
}
