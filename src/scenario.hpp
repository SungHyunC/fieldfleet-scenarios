#ifndef FIELDFLEET_SCENARIOS_CONFIG_HPP
#define FIELDFLEET_SCENARIOS_CONFIG_HPP

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <fieldfleet/planner.hpp>

namespace fieldfleet::scenarios {

struct Pad {
    planner::Cell cell;
    double altitude_m;
};

struct Crash {
    int tick;
    int drone;
};

struct Closure {
    int start_tick;
    int end_tick;
    planner::Cell cell;
};

struct Scenario {
    std::string name;
    int width;
    int height;
    double cell_m;
    double separation_m;
    int max_ticks;
    std::vector<planner::CellRect> zones;
    std::vector<planner::Cell> survey_cells;
    std::vector<Pad> pads;
    std::optional<Crash> crash;
    std::optional<Closure> closure;
};

Scenario load_scenario(const std::filesystem::path& path);

}  // namespace fieldfleet::scenarios

#endif
