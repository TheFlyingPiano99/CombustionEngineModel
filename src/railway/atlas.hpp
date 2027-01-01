#pragma once
#include "common/geometry.hpp"
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace SimulatorSandbox::trains {
// Local metres in the same revision as the operational snapshot.
struct Atlas {
    struct Stop { Vector3 position; std::string name; };
    struct Locomotive { std::uint64_t service; Vector3 position; float heading; };
    std::shared_ptr<const std::vector<Stop>> stations;
    std::optional<Locomotive> train;
};
}
