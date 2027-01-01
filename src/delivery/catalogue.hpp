#pragma once
#include "delivery/client.hpp"
#include <random>
#include <filesystem>

namespace SimulatorSandbox {

namespace delivery {
struct Catalogue {
    using List=std::vector<std::string>;
    std::map<std::string,List> groups,trades;
    int low,high,range;
    explicit Catalogue(const std::filesystem::path&);
    Resident generate(State&,Stop,std::mt19937&,const Resident* relative=nullptr) const;
    Offer parcel(const Resident&,const Resident&,std::mt19937&,bool personal) const;
};
}

} // namespace SimulatorSandbox
