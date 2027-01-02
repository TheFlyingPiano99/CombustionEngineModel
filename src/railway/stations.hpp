#pragma once
#include "railway/path.hpp"
#include <functional>
#include <ctime>
#include <thread>
#include <atomic>
#include <filesystem>

namespace SimulatorSandbox::trains {
struct Place {
    std::string id,name;
    world::Geodetic location;
    int layer=0;
    bool platform=false;
    std::vector<std::string> members;
};
using Places=std::vector<Place>;
Places parsePlaces(std::string_view json);
struct Site { std::string id,name; double s; std::vector<std::string> platforms; };
bool platformFits(const Path&,double station,double trainLength);
std::vector<Site> match(const Places&,const world::LocalFrame&,const Path&,double length);

class StationStream {
public:
    using Download=std::function<bool(const std::string&,std::string&,std::stop_token)>;
    StationStream()=default;
    StationStream(const StationStream&)=delete;
    // Publication is immutable and always tagged with its area.
    struct Result { world::TileKey tile; Places stops; std::time_t expires=0; };
    std::atomic<std::shared_ptr<const Result>> latest;
    void request(world::Geodetic);
    static Places fetch(world::TileKey,const std::filesystem::path&,std::string,
                        Download,std::stop_token,std::time_t now=std::time(nullptr),std::time_t* expires=nullptr);
private:
    using Clock=std::chrono::steady_clock;
    Clock::time_point retry{};
    std::atomic<bool> busy=false;
    std::jthread thread;
};
}
