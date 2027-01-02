#pragma once
#include "railway/dynamics.hpp"
#include "railway/atlas.hpp"
#include "world/level_crossing.hpp"
#include <deque>
#include "railway/deck.hpp"
#include "railway/stations.hpp"
#include "railway/worker.hpp"
#include "railway/upload.hpp"
#include "render/procedural_plume.hpp"
#include "render/scene_vertex.hpp"

namespace SimulatorSandbox::trains {
struct Gate {
    Id id;
    double x,y,half;
    int layer;
    bool closed,clear;
    uint64_t revision=0;
};
struct Simulation {
    // Full crate bindings survive coalesced submissions. Only the scene integrates
    // free bodies. Dormant loads retain their saved wagon-local transforms.
    struct Manifest {
        uint64_t serial=0;
        std::map<Id,Id> carriers;
    };
    struct Input {
        uint64_t revision=0,throwNumber=0,recoverNumber=0;
        std::shared_ptr<const Network> network;
        Vec eye{},wind{};
        std::optional<Vec> pickedLever;
        double close=150,reach=750,utc=0,datum=0;
        bool lights=false,online=false,liveOnly=false;
        world::Geodetic origin;
        std::vector<Gate> gates;
        Manifest loads;
        std::shared_ptr<Upload> upload;
    };
    struct Safety {
        uint64_t revision;
        Atlas atlas;
        std::set<Id> holds,remoteClosed;
        std::string message;
        uint64_t tick=0,accepted=0;
        std::set<Id> rejected;
        std::vector<delivery::Deck> decks;
    };
    struct Visual {
        uint64_t revision;
        std::vector<SceneVertex> vertices;
        struct Card {Vec p;float yaw;Type type;};
        std::vector<Card> cards;
        std::vector<std::pair<Vec,Vec>> levers;
        std::vector<delivery::Deck> decks;
        std::shared_ptr<const Slice> slice;
        bool ready() const {return !slice || slice->ready();}
        Vec lamp{},direction{};
        Id lampOwner=0;
        bool light=false;
        Train::Detail detail=Train::Detail::point;
        double centre=0;
        uint64_t bodySteps=0,pointSteps=0,farSteps=0,tick=0;
        double simulationMs=0,geometryMs=0;
    };
    StationStream provider;
    std::shared_ptr<const StationStream::Result> records;
    std::vector<Site> sites;
    std::shared_ptr<const std::vector<Atlas::Stop>> mapStations;
    template<class Visit> void eachStation(const Train& t,Visit visit) const {
        for(size_t i=0;i<t.markers.size();++i) visit(t.markers[i],t.service.stops[i].name);
        for(auto& site:sites) {
            if(std::ranges::any_of(t.markers,[&](double m){return std::abs(m-site.s)<t.service.length+16;})) continue;
            visit(site.s,site.name);
        }
    }
    std::vector<std::shared_ptr<const StationStream::Result>> regions;
    std::string pending;
    struct StationBatch {
        std::weak_ptr<const Network> network;
        std::vector<std::pair<double,std::string>> visible;
        bool lights=false;
        std::shared_ptr<const Batch> mesh;
        std::vector<Station> buildings;
        std::vector<std::pair<size_t,bool>> seated;
        std::vector<std::pair<Vec,Vec>> levers;
        // A weak reference never pins an extra upload slot. Replacing the
        // station or turnout batch automatically invalidates the reuse key.
        std::weak_ptr<const Visual> farFrame;
        Vec farEye{};
        double farUtc=0,farReach=0;
        uint64_t farTick=0;
    } scenery;
    Batch moving; // Worker scratch, never retained by submitted frames.
    std::shared_ptr<const Network> last;
    std::optional<world::Geodetic> origin;
    double datum=0;
    void rebase(const Input&);
    std::optional<Train> train;
    Dispatcher dispatch;
    std::vector<Block> sections;
    struct Crossing {
        double s=0,half=0;
        bool clear=false,visible=false;
        world::CrossingGate controller;
    };
    std::map<Id,Crossing> gates;
    // Negative projections are valid only in the same immutable route frame.
    std::weak_ptr<const Network> projectionNetwork;
    std::map<Id,Gate> offRoute;
    std::map<Id,Point> switches;
    void points(const Input&,Safety&,double);
    uint64_t revision=0,command=0,recovery=0;
    bool held=false;
    double confirmedFrom=0,confirmedTo=0;
    uint64_t clockTick=0,accepted=0;
    std::set<Id> rejected;
    void transfer(const Manifest&);
    std::vector<delivery::Deck> decks(const Input&) const;
    double accumulated=0;
    // Retain scalar point samples only. Reconstruct parcels at promotion.
    struct Trail {double s,flow,fire,dt; Vec wind;};
    std::deque<Trail> history;
    clouds::Cloud cloud;
    clouds::Surface surface;
    clouds::Source steam;
    struct Vent { clouds::Source source; clouds::Cloud plume; };
    std::array<Vent,5> vents; // two cylinder ends per side, one safety discharge
    void exhaust(const Input&,Train::Detail,double);
    std::string error;

    std::shared_ptr<Safety> advance(const Input&,unsigned ticks,double dt);
    std::shared_ptr<Visual> draw(const Input&);
    void protect(const Input&,Safety&,double);
};
using RailwayWorker=Worker<Simulation>;
}
