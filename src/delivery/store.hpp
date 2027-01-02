#pragma once
#include "delivery/client.hpp"
#include <filesystem>
#include <future>
#include <optional>

namespace SimulatorSandbox {

namespace delivery {
namespace fs=std::filesystem;
State read(const fs::path& path);
void write(const fs::path& path,const State& state);

// Only the simulation owner publishes completed transactions. The worker
// receives a value copy and never accesses a live vehicle or inventory.
class Store {
    fs::path path;
    std::future<State> pending;
public:
    State state;
    std::string error;
    bool disabled=false;
    explicit Store(fs::path file);
    bool busy() const { return pending.valid(); }
    bool commit(State next);
    bool poll(bool wait=false);
    void flush();
    ~Store() { flush(); }
};
}

} // namespace SimulatorSandbox
