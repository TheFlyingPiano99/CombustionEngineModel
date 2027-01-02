#include "delivery/store.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <random>

namespace SimulatorSandbox {

namespace world {
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Geodetic,latitude_deg,longitude_deg,height_m)
}
namespace common::linearalgebra {
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Vec3,x,y,z)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Quat,x,y,z,w)
}

namespace delivery {
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Stop,site,heading,street,district,city,country)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Resident,id,family,partner,first,last,trade,woman,face,rate,home)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Cargo,site,carrier,local,orientation)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(Offer,id,sender,recipient,attempt,hangar,slot,goods,purpose,description,note,greeting,thanks,metres,pay,crate,cargo)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(State,next,tracked,seed,balance,residents,jobs,completed)

static State decode(const fs::path& file) {
    auto doc=nlohmann::json::parse(std::ifstream(file,std::ios::binary));
    const int version=doc.at("version").get<int>();
    if(version!=1 && !(version==2 && doc.value("railCarriers",false)) &&
       !(version==3 && doc.value("trailerCarriers",false))) throw std::domain_error("Unsupported delivery save version");
    auto s=doc.at("state").get<State>();
    const auto require=[](bool ok){if(!ok) throw std::runtime_error("Invalid delivery save");};
    require(s.balance>=0 && s.next && (!s.tracked || s.jobs.at(s.tracked).attempt));
    std::set<Id> ids;
    const auto claim=[&](Id id){require(id && id<s.next && ids.insert(id).second);};
    for(auto& [id,r]:s.residents) {
        claim(id);
        require(id==r.id && r.home.site.valid() && r.rate>=900 && r.rate<=1100);
        if(r.partner) require(s.residents.at(r.partner).partner==id);
    }
    std::set<std::pair<unsigned,unsigned>> occupied;
    for(auto& [id,o]:s.jobs) {
        claim(id);
        require(id==o.id && o.slot<slots && occupied.emplace(o.hangar,o.slot).second);
        require(o.pay>0 && s.residents.contains(o.sender) && s.residents.contains(o.recipient)
                && o.sender!=o.recipient && !s.completed.contains(o.key()));
        if(o.attempt) claim(o.attempt);
        if(o.crate) {
            claim(o.crate);
            require(o.attempt && o.cargo.site.valid());
            auto carrier=o.cargo.carrier;
            if(trailer(carrier)) require(version==3 && carrier!=trailerTag);
            if(wagon(carrier)) require(version>=2 && doc.value("railCarriers",false) && ((carrier>>32)&0xffff) && uint32_t(carrier));
        }
    }
    return s;
}

static fs::path backup(fs::path p) { return p+=".bak"; }
State read(const fs::path& path) {
    if(fs::exists(path)) {
        try { return decode(path); }
        catch(const std::domain_error&) { throw; }
        catch(const std::exception&) { if(!fs::exists(backup(path))) throw; }
    }
    if(fs::exists(backup(path))) return decode(backup(path));
    State fresh;
    fresh.seed=std::random_device{}();
    return fresh;
}
void write(const fs::path& path,const State& state) {
    fs::create_directories(path.parent_path());
    auto temp=path;
    temp+=".tmp";
    std::ofstream out;
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out.open(temp,std::ios::binary|std::ios::trunc);
    bool railway=false,trailers=false;
    for(auto& [id,o]:state.jobs) if(o.crate) {
        railway|=wagon(o.cargo.carrier);
        trailers|=trailer(o.cargo.carrier);
    }
    out<<nlohmann::json{{"version",trailers?3:railway?2:1},{"trailerCarriers",trailers},{"railCarriers",railway},{"state",state}};
    out.flush();
    out.close();
    if(fs::exists(path)) {
        bool valid=true;
        try { decode(path); }
        catch(const std::domain_error&) { throw; }
        catch(const std::exception&) { valid=false; }
        if(valid) {
            auto copy=backup(path);
            copy+=".tmp";
            fs::copy_file(path,copy,fs::copy_options::overwrite_existing);
            fs::rename(copy,backup(path));
        }
    }
    fs::rename(temp,path);
}
Store::Store(fs::path file):path(std::move(file)) {
    try {
        state=read(path);
        // Only slot zero is a stock vehicle. A spawned slot may be reused by
        // an unrelated truck on restart. Keep its saved geographic fallback.
        for(auto& [id,o]:state.jobs)
            if(!wagon(o.cargo.carrier) && !trailer(o.cargo.carrier) && (o.cargo.carrier & ((Id(1)<<47)-1))) o.cargo.carrier=UINT64_MAX;
    }
    catch(const std::exception& e) { disabled=true; error=e.what(); }
}
bool Store::commit(State next) {
    if(disabled || busy()) return false;
    pending=std::async(std::launch::async,[file=path,s=std::move(next)]() mutable {
        write(file,s);
        return std::move(s);
    });
    return true;
}
bool Store::poll(bool wait) {
    if(!busy() || (!wait && pending.wait_for(std::chrono::seconds(0))!=std::future_status::ready)) return false;
    try {
        auto next=pending.get();
        for(auto& [id,o]:next.jobs) if(o.crate && state.jobs.contains(id) && state.jobs.at(id).crate==o.crate)
            o.cargo=state.jobs.at(id).cargo;
        state=std::move(next);
        error.clear();
        return true;
    } catch(const std::exception& e) { error=e.what(); return false; }
}
void Store::flush() {
    poll(true);
    if(!disabled && !state.jobs.empty()) {
        try { write(path,state); }
        catch(const std::exception& e) { error=e.what(); }
    }
}
}

} // namespace SimulatorSandbox
