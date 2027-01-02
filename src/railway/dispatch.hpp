#pragma once
#include "railway/path.hpp"
#include <map>

namespace SimulatorSandbox::trains {
using Id=std::uint64_t;
struct Point {
    enum class Result { accepted, locked, moving, failed };
    double fraction=0;
    bool reverse=false,failed=false;
    Id owner=0;
    Result request(bool leg,Id service=0) {
        if(failed) return Result::failed;
        if(owner && (owner!=service || leg!=reverse)) return Result::locked;
        if(reverse!=leg && fraction!=double(reverse)) return Result::moving;
        reverse=leg;
        owner=service;
        return Result::accepted;
    }
    void advance(double dt) {
        if(failed) return;
        fraction=std::clamp(fraction+(reverse?1:-1)*dt/.8,0.,1.);
    }
    bool confirmed(Id service,bool branch) const {
        return !failed && owner==service && service && branch==reverse && fraction==double(reverse);
    }
};
struct Block {
    Id key;
    double start,end;
};
struct Dispatcher {
    using Line=std::pair<bool,Id>;
    std::map<std::pair<Line,Line>,Id> keys;
    std::map<Id,Id> locks;
    // A physical source and both directions of traversal share one key.
    // The pair of source identities similarly names both sides of a diamond.
    std::vector<Block> blocks(const Path& path) {
        const auto& net=*path.network;
        auto line=[&](size_t i) {
            auto id=net.curves[i].source.id;
            return Line{id.has_value(),id.value_or(i)};
        };
        auto key=[&](size_t a,size_t b) {
            auto x=line(a),y=line(b);
            if(y<x) std::swap(x,y);
            return keys.try_emplace(std::pair{x,y},keys.size()+1).first->second;
        };
        std::vector<Block> result;
        for(auto leg:path.legs) {
            auto& e=net.edges[leg.edge];
            result.push_back({key(e.route,e.route),leg.start,leg.start+e.length()});
            for(auto& c:net.conflicts) {
                if(c.line!=e.route || c.other==SIZE_MAX ||
                   c.distance<std::min(e.from,e.to) || c.distance>std::max(e.from,e.to)) continue;
                double s=leg.start+std::abs(c.distance-e.from);
                result.push_back({key(c.line,c.other),s-8,s+8});
            }
        }
        return result;
    }
    std::map<Id,Point> points;
    std::map<Id,std::set<Id>> crossingUsers;
    bool protectCrossing(Id gate,Id service,bool requested,bool wreck) {
        if(requested) crossingUsers[gate].insert(service);
        auto it=crossingUsers.find(gate);
        if(it==crossingUsers.end()) return false;
        if(!requested && !wreck) it->second.erase(service);
        if(!it->second.empty()) return true;
        crossingUsers.erase(it);
        return false;
    }
    // Acquire the whole section through the next safe refuge in one pass.
    struct Request {Id service; std::vector<Id> section;};
    std::vector<Request> queue;
    void reserve(Id id,std::vector<Id> keys) {
        auto waiting=std::ranges::find(queue,id,&Request::service);
        if(waiting==queue.end()) queue.push_back({id,std::move(keys)});
        else waiting->section=std::move(keys);
    }
    void grant() {
        std::set<Id> pending;
        std::erase_if(queue,[&](const auto& request) {
            for(auto key:request.section) {
                auto p=locks.find(key);
                if((p!=locks.end() && p->second!=request.service) ||
                   (p==locks.end() && pending.contains(key))) {
                    pending.insert(request.section.begin(),request.section.end());
                    return false;
                }
            }
            for(auto key:request.section) locks[key]=request.service;
            return true;
        });
    }
    // Authority is measured from the actual leading buffer. Include a
    // complete train length past the exit before granting a new section.
    double authority(Id service,std::span<const Block> route,double lead,double tail,
                     double horizon,bool wreck) {
        const int direction=lead>tail?1:-1;
        double occupied=std::abs(lead-tail);
        auto entry=[&](const Block& b){return direction>0?b.start-lead:lead-b.end;};
        auto exit=[&](const Block& b){return direction>0?b.end-lead:lead-b.start;};
        double stop=std::numeric_limits<double>::infinity();
        double through=horizon;
        for(auto& b:route) {
            if(exit(b)<-occupied-5 || entry(b)>horizon) continue;
            if(entry(b)>0) through=std::max(through,exit(b)+occupied+5);
            else {
                // Existing occupancy precedes approaching traffic, including
                // immediately after a reversal or a geometry publication.
                auto owner=locks.try_emplace(b.key,service).first;
                if(owner->second!=service) stop=0;
            }
        }
        std::set<Id> needed;
        for(auto& b:route) {
            if(exit(b)<-occupied-5) continue;
            auto held=locks.find(b.key);
            if(entry(b)<=through || (held!=locks.end() && held->second==service)) needed.insert(b.key);
        }
        if(!wreck) {
            for(auto it=locks.begin();it!=locks.end();) {
                auto [key,owner]=*it++;
                if(owner==service && !needed.contains(key)) release(service,key);
            }
            reserve(service,{needed.begin(),needed.end()});
        } else std::erase_if(queue,[&](auto& r){return r.service==service;});
        grant();
        for(auto& b:route) {
            if(!needed.contains(b.key) || exit(b)<-occupied-5) continue;
            auto it=locks.find(b.key);
            if(it==locks.end() || it->second!=service) stop=std::min(stop,std::max(0.,entry(b)-5));
        }
        return stop;
    }
    void release(Id service,Id key) {
        auto it=locks.find(key);
        if(it!=locks.end() && it->second==service) {
            locks.erase(it);
            auto sw=points.find(key);
            if(sw!=points.end() && sw->second.owner==service) sw->second.owner=0;
        }
    }
};
}
