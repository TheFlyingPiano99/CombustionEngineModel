#include "delivery/catalogue.hpp"
#include <pugixml.hpp>
#include <sstream>

namespace SimulatorSandbox {

namespace delivery {
namespace {
auto& pick(const auto& pool,std::mt19937& rng) {
    return *std::next(pool.begin(),rng()%pool.size());
}
void replace(std::string& line,const std::string& key,const std::string& value) {
    for(auto at=line.find(key);at!=line.npos;at=line.find(key,at+value.size()))
        line.replace(at,key.size(),value);
}
}
Catalogue::Catalogue(const std::filesystem::path& path) {
    pugi::xml_document doc;
    if(auto r=doc.load_file(path.c_str());!r) throw std::runtime_error(path.string()+": "+r.description());
    auto root=doc.child("catalogue");
    low=root.attribute("minRate").as_int();
    high=root.attribute("maxRate").as_int();
    range=root.attribute("range").as_int();
    if(low<900 || high>1100 || low>high || range<=0) throw std::runtime_error("Invalid delivery rates or range");
    for(auto node:root.children()) {
        const bool trade=std::string_view(node.name())=="trade";
        std::string key=trade?node.attribute("name").value():node.name();
        auto& table=trade?trades:groups;
        if(key.empty() || table.contains(key)) throw std::runtime_error("Missing or duplicate catalogue key "+key);
        auto& list=table[key];
        std::istringstream input(node.child_value());
        for(std::string item;std::getline(input,item,'|');) {
            if(item.find_first_not_of(" \n\t\r")==item.npos) throw std::runtime_error("Empty entry in "+key);
            if(key=="descriptions") {
                auto test=item;
                for(auto token:{"{name}","{goods}"}) {
                    if(!test.contains(token)) throw std::runtime_error(std::string("Missing description field ")+token);
                    replace(test,token,"");
                }
                if(test.find_first_of("{}")!=test.npos) throw std::runtime_error("Unknown description field "+item);
            }
            if(key=="hair" && (item.size()!=6 || item.find_first_not_of("0123456789abcdefABCDEF")!=item.npos))
                throw std::runtime_error("Invalid hair colour "+item);
            list.push_back(item);
        }
        if(list.empty()) throw std::runtime_error("Missing choices for "+key);
    }
    for(auto key:{"women","men","families","streets","districts","hair","family","love","workNotes",
                  "familyNotes","loveNotes","descriptions","greetings","thanks","countries"})
        if(!groups.contains(key)) throw std::runtime_error(std::string("Missing delivery pool ")+key);
    if(groups.at("countries").size()<7) throw std::runtime_error("Missing country for a workshop");
    if(trades.empty()) throw std::runtime_error("No delivery trades");
}

Resident Catalogue::generate(State& s,Stop home,std::mt19937& rng,const Resident* relative) const {
    Resident r;
    r.id=s.next++;
    r.family=relative?relative->family:r.id;
    r.woman=rng()%2;
    r.first=pick(groups.at(r.woman?"women":"men"),rng);
    r.last=relative?relative->last:pick(groups.at("families"),rng);
    r.trade=pick(trades,rng).first;
    r.rate=low+rng()%(high-low+1);
    r.face=(rng()&0xff000000u)|std::stoul(pick(groups.at("hair"),rng),nullptr,16);
    if(home.district.empty()) home.district=pick(groups.at("districts"),rng);
    if(home.street.empty()) home.street=std::to_string(1+rng()%180)+" "+pick(groups.at("streets"),rng);
    r.home=std::move(home);
    return r;
}

Offer Catalogue::parcel(const Resident& a,const Resident& b,std::mt19937& rng,bool personal) const {
    if(a.id==b.id) throw std::invalid_argument("Sender and recipient must differ");
    Offer o;
    o.sender=a.id;
    o.recipient=b.id;
    if(personal && a.family==b.family) o.purpose="family";
    else if(personal && a.woman!=b.woman && a.partner==b.id && b.partner==a.id) o.purpose="love";
    else o.purpose="work";
    o.goods=pick(o.purpose=="work"?trades.at(a.trade):groups.at(o.purpose),rng);
    o.description=pick(groups.at("descriptions"),rng);
    replace(o.description,"{name}",b.name());
    replace(o.description,"{goods}",o.goods);
    o.note=pick(groups.at(o.purpose+"Notes"),rng);
    o.greeting=pick(groups.at("greetings"),rng);
    o.thanks=pick(groups.at("thanks"),rng);
    replace(o.greeting,"{goods}",o.goods);
    replace(o.thanks,"{goods}",o.goods);
    return o;
}
}

} // namespace SimulatorSandbox
