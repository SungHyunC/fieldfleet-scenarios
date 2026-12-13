#include "scenario.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace fieldfleet::scenarios {
namespace {

void require(bool valid, const char* message) {
    if (!valid) {
        throw std::invalid_argument(message);
    }
}

planner::Cell cell(const YAML::Node& node) {
    require(node.IsSequence() && node.size() == 2, "Cell must be [column, row]");
    return {node[0].as<int>(), node[1].as<int>()};
}

}  // namespace

Scenario load_scenario(const std::filesystem::path& path) {
    const auto root = YAML::LoadFile(path.string());
    const auto grid = root["grid"];
    Scenario config{};
    config.name = root["name"].as<std::string>();
    config.width = grid["width"].as<int>();
    config.height = grid["height"].as<int>();
    config.cell_m = grid["cell_m"].as<double>();
    config.separation_m = root["separation_m"].as<double>();
    config.max_ticks = root["max_ticks"].as<int>();
    require(!config.name.empty(), "Scenario name must be nonempty");
    require(config.width > 0 && config.width <= 100 && config.height > 0 && config.height <= 100,
            "Grid dimensions must be in [1, 100]");
    require(std::isfinite(config.cell_m) && config.cell_m >= 0.1 && config.cell_m <= 100.0,
            "Cell size must be in [0.1, 100] m");
    require(std::isfinite(config.separation_m) && config.separation_m > 0,
            "Separation threshold must be positive and finite");
    require(config.max_ticks > 0 && config.max_ticks <= 10000, "max_ticks must be in [1, 10000]");

    require(root["no_fly_zones"].IsSequence() && root["survey_cells"].IsSequence()
            && root["pads"].IsSequence(), "Zones, survey cells and pads must be lists");
    planner::OccupancyGrid occupancy(config.width, config.height, config.cell_m);
    for (const auto& zone : root["no_fly_zones"]) {
        planner::CellRect rect{cell(zone["min"]), cell(zone["max"])};
        occupancy.block_rectangle(rect);
        config.zones.push_back(rect);
    }
    for (const auto& node : root["survey_cells"]) {
        const auto task = cell(node);
        require(occupancy.contains(task) && !occupancy.is_blocked(task), "Survey cell must be free");
        require(std::find(config.survey_cells.begin(), config.survey_cells.end(), task)
                == config.survey_cells.end(), "Duplicate survey cell");
        config.survey_cells.push_back(task);
    }
    require(!config.survey_cells.empty(), "A scenario needs at least one survey cell");
    for (const auto& node : root["pads"]) {
        const auto home = cell(node["cell"]);
        const auto altitude = node["altitude_m"].as<double>();
        require(occupancy.contains(home) && !occupancy.is_blocked(home), "Pad cell must be free");
        require(std::isfinite(altitude) && altitude >= 0.1 && altitude <= 100,
                "Pad cruise altitude must be in [0.1, 100] m");
        config.pads.push_back({home, altitude});
    }
    require(!config.pads.empty() && config.pads.size() <= 16
            && config.pads.size() <= config.survey_cells.size(), "Invalid fleet size for the task catalog");

    if (const auto fault = root["crash"]) {
        Crash crash{fault["tick"].as<int>(), fault["drone"].as<int>()};
        require(crash.tick > 0 && crash.tick <= config.max_ticks && crash.drone >= 0
                && crash.drone < static_cast<int>(config.pads.size()), "Crash tick or drone is out of range");
        config.crash = crash;
    }
    if (const auto event = root["temporary_closure"]) {
        Closure closure{event["start_tick"].as<int>(), event["end_tick"].as<int>(), cell(event["cell"])};
        require(closure.start_tick > 0 && closure.start_tick < closure.end_tick
                && closure.end_tick <= config.max_ticks, "Invalid temporary closure interval");
        require(occupancy.contains(closure.cell) && !occupancy.is_blocked(closure.cell),
                "Temporary closure must be a free cell");
        require(std::none_of(config.pads.begin(), config.pads.end(), [&](const Pad& pad) {
            return pad.cell == closure.cell;
        }), "Temporary closure cannot cover a pad");
        config.closure = closure;
    }
    return config;
}

}  // namespace fieldfleet::scenarios
