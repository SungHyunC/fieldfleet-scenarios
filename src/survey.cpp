#include <fieldfleet_scenarios/survey.hpp>

#include "scenario.hpp"

#include <fieldfleet/behavior.hpp>
#include <fieldfleet/coordinator.hpp>
#include <fieldfleet/sim.hpp>

#include <algorithm>
#include <cmath>
#include <random>
#include <set>
#include <stdexcept>
#include <utility>

namespace fieldfleet::scenarios {
namespace {

namespace mission = fieldfleet::behavior;
namespace fleet = fieldfleet::coordinator;
using nlohmann::json;

constexpr double dt = step_ns / 1e9;
constexpr double position_epsilon = 1e-7;
constexpr const char* topic_state = "transition";

struct Motion {
    sim::Command command;
    std::optional<planner::Cell> destination;
};

struct Vehicle {
    mission::Mission behavior;
    int movement_period;
    Motion motion;
};

fleet::GridSpec survey_grid(const Scenario& config) {
    fleet::GridSpec result{config.width, config.height, config.cell_m, {}, {}};
    std::set<std::pair<int, int>> cells;
    for (const auto& task : config.survey_cells) {
        cells.emplace(task.x, task.y);
    }
    for (int y = 0; y < config.height; ++y) {
        for (int x = 0; x < config.width; ++x) {
            if (!cells.count({x, y})) {
                result.excluded_cells.push_back({x, y});
            }
        }
    }
    return result;
}

json zone_bounds(double scale, planner::CellRect rect) {
    return {{"xmin_m", rect.min.x * scale}, {"ymin_m", rect.min.y * scale},
            {"xmax_m", (rect.max.x + 1) * scale}, {"ymax_m", (rect.max.y + 1) * scale}};
}

json event(const char* kind, int drone, std::string detail) {
    return {{"kind", kind}, {"drone_id", drone}, {"detail", std::move(detail)}};
}

planner::PlanResult route(const planner::OccupancyGrid& map, sim::Position from, planner::Cell to) {
    return planner::plan_world(map, {from.x, from.y}, map.cell_center(to),
                               {planner::Connectivity::four, 0});
}

Motion motion_for(const planner::OccupancyGrid& map, const mission::Command& command,
                  const sim::DroneState& drone, const planner::PlanResult& survey_path,
                  const planner::PlanResult& home_path, bool movement_tick) {
    switch (command.action) {
    case mission::Action::climb:
    case mission::Action::land:
        return {{0.0, std::nullopt, (command.target->z_m - drone.position.z) / dt}, std::nullopt};
    case mission::Action::navigate_to_survey:
    case mission::Action::navigate_home: {
        const auto& path = command.action == mission::Action::navigate_home ? home_path : survey_path;
        if (path.path.size() < 2) {
            return {};
        }
        const auto next_cell = path.path[1];
        const auto next = map.cell_center(next_cell);
        const double dx = next.x_m - drone.position.x;
        const double dy = next.y_m - drone.position.y;
        const double heading = std::atan2(dy, dx);
        const double turn = std::remainder(heading - drone.yaw_rad, 2.0 * sim::pi);
        if (std::abs(turn) > position_epsilon || !movement_tick) {
            return {{0.0, heading, 0.0}, std::nullopt};
        }
        return {{std::hypot(dx, dy) / dt, heading, 0.0}, next_cell};
    }
    default:
        return {};
    }
}

void reassign(fleet::SurveyCoordinator& coordinator, int lost, json& events) {
    const auto unfinished = coordinator.assigned_tasks(lost);
    coordinator.fail_drone(lost);
    for (const auto task : unfinished) {
        if (const auto owner = coordinator.task_state(task).assignee) {
            auto change = event("reassignment", *owner, "task " + std::to_string(task)
                                + " reassigned from drone " + std::to_string(lost)
                                + " to drone " + std::to_string(*owner));
            change["task_id"] = task;
            change["from_drone_id"] = lost;
            events.push_back(std::move(change));
        }
    }
}

void sample_vehicle(const Scenario& config, const planner::OccupancyGrid& map,
                    fleet::SurveyCoordinator& coordinator, const sim::DroneState& drone,
                    int tick, Vehicle& vehicle, json& events) {
    const auto id = static_cast<int>(drone.id);
    const auto& pad = config.pads[id];
    const auto state = vehicle.behavior.state();
    const auto current = vehicle.behavior.command();
    const auto owned = coordinator.assigned_tasks(id);
    const auto home_path = route(map, drone.position, pad.cell);

    mission::Events input;
    auto task_id = current.task_id;
    if (!task_id && !owned.empty() && (state == mission::State::idle || state == mission::State::hold)) {
        task_id = owned.front();
        const auto& target = coordinator.task(*task_id).center_m;
        input.assignment = mission::Assignment{*task_id, {target.x, target.y, pad.altitude_m}};
    }
    if (state == mission::State::survey) {
        input.completed_survey = current.task_id;
    }
    const auto counts = coordinator.coverage();
    input.request_return = counts.completed == counts.total()
        && (!config.crash || tick >= config.crash->tick);

    planner::PlanResult survey_path;
    if (task_id) {
        const auto cell = coordinator.task(*task_id).cell;
        survey_path = route(map, drone.position, {cell.column, cell.row});
    }
    const mission::Telemetry telemetry{tick * dt, {drone.position.x, drone.position.y, drone.position.z},
        drone.yaw_rad, drone.position.z <= position_epsilon, 1.0,
        !task_id || survey_path.status == planner::PlanStatus::found,
        home_path.status == planner::PlanStatus::found,
        drone.mode == sim::DroneMode::crashed ? mission::Fault::critical : mission::Fault::none};
    const auto update = vehicle.behavior.step(telemetry, input);
    if (const auto& transition = update.transition) {
        const std::string from = mission::to_string(transition->from);
        const std::string to = mission::to_string(transition->to);
        const std::string reason = mission::to_string(transition->reason);
        auto change = event(topic_state, id, from + " -> " + to + " (" + reason + ")");
        change.update(json{{"from", from}, {"to", to}, {"reason", reason}});
        events.push_back(std::move(change));
    }
    if (update.assignment == mission::EventStatus::accepted) {
        auto assignment = event("assignment", id, "started task " + std::to_string(*task_id));
        assignment["task_id"] = *task_id;
        events.push_back(std::move(assignment));
    }
    if (update.completed_survey == mission::EventStatus::accepted) {
        if (coordinator.complete_task(id, *task_id) != fleet::CompletionResult::completed) {
            throw std::logic_error("Behavior completion disagrees with task ownership");
        }
        auto completion = event("task_completed", id, "completed task " + std::to_string(*task_id));
        completion["task_id"] = *task_id;
        events.push_back(std::move(completion));
    }
    vehicle.motion = motion_for(map, update.command, drone, survey_path, home_path,
                                (tick + 1) % vehicle.movement_period == 0);
}

}  // namespace

bool run(const std::filesystem::path& yaml_path, std::int64_t seed,
         const std::function<void(const json&)>& observe) {
    const auto config = load_scenario(yaml_path);
    planner::OccupancyGrid map(config.width, config.height, config.cell_m);
    auto zones = json::array();
    for (const auto& zone : config.zones) {
        map.block_rectangle(zone);
        zones.push_back(zone_bounds(config.cell_m, zone));
    }

    std::vector<sim::DroneStart> starts;
    std::vector<Vehicle> vehicles;
    std::mt19937_64 random(static_cast<std::uint64_t>(seed));
    for (const auto& pad : config.pads) {
        const auto home = map.cell_center(pad.cell);
        const auto id = static_cast<int>(starts.size());
        starts.push_back({{home.x_m, home.y_m, 0}, 0});
        mission::Config behavior;
        behavior.drone_id = id;
        behavior.home = {home.x_m, home.y_m, 0};
        behavior.takeoff_height_m = pad.altitude_m;
        behavior.horizontal_tolerance_m = position_epsilon;
        behavior.vertical_tolerance_m = position_epsilon;
        behavior.assignment_wait_s = (config.max_ticks + 1) * dt;
        behavior.contingency_wait_s = 10;
        vehicles.push_back({mission::Mission(behavior), 1 + static_cast<int>(random() % 3), {}});
    }

    std::vector<sim::ScheduledFault> faults;
    if (config.crash) {
        faults.push_back(sim::ScheduledFault::crash(config.crash->tick, config.crash->drone));
    }
    sim::Simulator simulator({dt, {config.cell_m / dt + position_epsilon, sim::pi / dt, 4.0}, 0},
                             starts, std::move(faults));
    fleet::SurveyCoordinator coordinator(survey_grid(config), static_cast<int>(starts.size()));
    auto catalog = json::array();
    for (const auto& task : coordinator.tasks()) {
        catalog.push_back({{"id", task.id}, {"x_m", task.center_m.x}, {"y_m", task.center_m.y}});
    }

    std::set<std::pair<int, int>> prior_alerts;
    for (int tick = 0; tick <= config.max_ticks; ++tick) {
        auto events = json::array();
        auto temporary_zones = json::array();
        if (const auto& closure = config.closure) {
            const bool closed = tick >= closure->start_tick && tick < closure->end_tick;
            map.set_blocked(closure->cell, closed);
            if (closed) {
                temporary_zones.push_back(zone_bounds(config.cell_m, {closure->cell, closure->cell}));
            }
            if (tick == closure->start_tick || tick == closure->end_tick) {
                events.push_back({{"kind", "route"}, {"drone_id", nullptr},
                                  {"detail", closed ? "corridor closed" : "corridor reopened"}});
            }
        }
        if (tick > 0) {
            std::vector<sim::Command> commands;
            for (const auto& vehicle : vehicles) {
                auto command = vehicle.motion.command;
                if (vehicle.motion.destination && map.is_blocked(*vehicle.motion.destination)) {
                    command.horizontal_speed_mps = 0.0;
                }
                commands.push_back(command);
            }
            simulator.step(commands);
        }
        for (const auto& fault : simulator.events()) {
            const auto id = static_cast<int>(fault.drone_id);
            events.push_back(event("crash", id, "scheduled simulator crash"));
            reassign(coordinator, id, events);
        }

        auto drones = json::array();
        std::vector<fleet::DronePosition> positions;
        bool all_landed = true;
        bool unexpected_failure = false;
        for (const auto& drone : simulator.states()) {
            auto& vehicle = vehicles[drone.id];
            const auto& p = drone.position;
            const auto cell = map.world_to_cell({p.x, p.y});
            if (!cell || map.is_blocked(*cell)) {
                throw std::runtime_error("A sampled position is outside the free grid at tick " + std::to_string(tick));
            }
            sample_vehicle(config, map, coordinator, drone, tick, vehicle, events);
            const auto id = static_cast<int>(drone.id);
            const auto state = vehicle.behavior.state();
            const bool failed = drone.mode == sim::DroneMode::crashed || state == mission::State::failed;
            if (failed && coordinator.is_active(id)) {
                unexpected_failure = true;
                reassign(coordinator, id, events);
            }
            all_landed = all_landed && (failed || state == mission::State::landed);
            positions.push_back({id, {p.x, p.y, p.z}});
            const auto task = vehicle.behavior.command().task_id;
            drones.push_back({{"id", id}, {"x_m", p.x}, {"y_m", p.y}, {"z_m", p.z},
                {"state", mission::to_string(state)}, {"failed", failed},
                {"task_id", task ? json(*task) : json(nullptr)}, {"movement_period_ticks", vehicle.movement_period}});
        }

        const auto separation = coordinator.check_separation(positions, config.separation_m);
        std::set<std::pair<int, int>> active_alerts;
        for (const auto& pair : separation.alerts) {
            active_alerts.emplace(pair.first, pair.second);
            if (!prior_alerts.count({pair.first, pair.second})) {
                auto alert = event("separation", pair.first, "drones " + std::to_string(pair.first) + " and "
                                   + std::to_string(pair.second) + " entered the separation threshold");
                alert.update(json{{"other_drone_id", pair.second}, {"distance_m", pair.distance_m}});
                events.push_back(std::move(alert));
            }
        }
        prior_alerts = std::move(active_alerts);

        auto assignments = json::array();
        for (const auto& task : coordinator.tasks()) {
            const auto state = coordinator.task_state(task.id);
            const char* status = state.status == fleet::TaskStatus::completed ? "completed"
                : state.status == fleet::TaskStatus::assigned ? "assigned" : "pending";
            assignments.push_back({{"id", task.id}, {"status", status},
                {"owner", state.assignee ? json(*state.assignee) : json(nullptr)}});
        }
        const auto coverage = coordinator.coverage();
        const bool success = all_landed && coverage.completed == coverage.total()
            && separation.active_drones > 0 && !unexpected_failure;
        const bool exhausted = tick == config.max_ticks || unexpected_failure || separation.active_drones == 0;
        json frame{{"schema_version", 1}, {"scenario", config.name}, {"seed", seed}, {"tick", tick},
            {"time_s", simulator.elapsed_seconds()}, {"drones", std::move(drones)},
            {"completed_tasks", coverage.completed}, {"total_tasks", coverage.total()},
            {"min_separation_m", separation.minimum ? json(separation.minimum->distance_m) : json(nullptr)},
            {"events", std::move(events)}, {"no_fly_zones", zones},
            {"temporary_no_fly_zones", std::move(temporary_zones)}, {"tasks", std::move(assignments)},
            {"status", success ? "completed" : exhausted ? "incomplete" : "running"}};
        if (tick == 0) {
            frame["task_catalog"] = catalog;
        }
        observe(frame);
        if (success || exhausted) {
            return success;
        }
    }
    return false;
}

}  // namespace fieldfleet::scenarios
