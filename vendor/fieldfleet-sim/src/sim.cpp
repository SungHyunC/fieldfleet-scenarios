#include <fieldfleet/sim.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace fieldfleet::sim {
namespace {

constexpr Tick last_tick = std::numeric_limits<Tick>::max();

bool finite_position(const Position& position) noexcept {
    return std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z);
}

bool valid_limit(double limit, double step_seconds) noexcept {
    return std::isfinite(limit) && limit >= 0.0 && std::isfinite(limit * step_seconds);
}

bool valid_scale(double scale) noexcept {
    return scale > 0.0 && scale < 1.0;
}

double wrap_heading(double radians) noexcept {
    double wrapped = std::fmod(radians, 2.0 * pi);
    if (wrapped >= pi) {
        wrapped -= 2.0 * pi;
    } else if (wrapped < -pi) {
        wrapped += 2.0 * pi;
    }
    return wrapped;
}

void validate_config(const Config& config) {
    if (!std::isfinite(config.step_seconds) || config.step_seconds <= 0.0) {
        throw std::invalid_argument("step_seconds must be finite and positive");
    }
    if (!std::isfinite(config.ground_z_m)) {
        throw std::invalid_argument("ground_z_m must be finite");
    }
    if (!valid_limit(config.limits.horizontal_speed_mps, config.step_seconds) ||
        !valid_limit(config.limits.yaw_rate_rad_per_sec, config.step_seconds) ||
        !valid_limit(config.limits.vertical_speed_mps, config.step_seconds)) {
        throw std::invalid_argument("limits must be finite, nonnegative and finite per step");
    }
}

void validate_schedule(std::vector<ScheduledFault>& faults, std::size_t drone_count) {
    const auto fault_key = [](const ScheduledFault& fault) {
        return std::tie(fault.tick, fault.drone_id, fault.kind);
    };
    std::sort(faults.begin(), faults.end(), [fault_key](const auto& left, const auto& right) {
        return fault_key(left) < fault_key(right);
    });

    std::vector<Tick> recovery_ticks(drone_count);
    const ScheduledFault* previous = nullptr;
    for (const auto& fault : faults) {
        if (fault.tick == 0 || fault.drone_id >= drone_count) {
            throw std::invalid_argument("fault needs a positive tick and a valid drone ID");
        }
        if (previous && fault_key(*previous) == fault_key(fault)) {
            throw std::invalid_argument("duplicate fault kind for the same tick and drone");
        }
        if (fault.kind == FaultKind::crash) {
            if (fault.duration_ticks != 0 || fault.limit_scale != 0.0) {
                throw std::invalid_argument("a crash needs zero duration and limit scale");
            }
        } else if (fault.kind == FaultKind::degradation) {
            if (fault.duration_ticks == 0 || fault.duration_ticks > last_tick - fault.tick ||
                !valid_scale(fault.limit_scale)) {
                throw std::invalid_argument("degradation needs a valid duration and scale in (0, 1)");
            }
            if (fault.tick < recovery_ticks[fault.drone_id]) {
                throw std::invalid_argument("degradation intervals for one drone cannot overlap");
            }
            recovery_ticks[fault.drone_id] = fault.tick + fault.duration_ticks;
        } else {
            throw std::invalid_argument("unknown fault kind");
        }
        previous = &fault;
    }
}

void apply_motion(DroneState& state, const Command& command, const Config& config) {
    const double dt = config.step_seconds;
    const double scale = state.limit_scale;
    if (command.heading_rad) {
        const double target = wrap_heading(*command.heading_rad);
        const double error = wrap_heading(target - state.yaw_rad);
        const double turn_limit = config.limits.yaw_rate_rad_per_sec * scale * dt;
        state.yaw_rad = wrap_heading(state.yaw_rad + std::clamp(error, -turn_limit, turn_limit));
    }

    state.horizontal_speed_mps = std::min(command.horizontal_speed_mps,
                                          config.limits.horizontal_speed_mps * scale);
    const double distance = state.horizontal_speed_mps * dt;
    state.position.x += distance * std::cos(state.yaw_rad);
    state.position.y += distance * std::sin(state.yaw_rad);

    const double climb_limit = config.limits.vertical_speed_mps * scale;
    state.vertical_speed_mps = std::clamp(command.vertical_speed_mps, -climb_limit, climb_limit);
    const double next_z = state.position.z + state.vertical_speed_mps * dt;
    if (next_z <= config.ground_z_m && state.vertical_speed_mps < 0.0) {
        const double floor_speed = (config.ground_z_m - state.position.z) / dt;
        state.vertical_speed_mps = std::max(state.vertical_speed_mps, floor_speed);
        state.position.z = config.ground_z_m;
    } else {
        state.position.z = next_z;
    }

    if (!finite_position(state.position)) {
        throw std::overflow_error("drone position overflow");
    }
}

Tick sample_below(std::mt19937_64& engine, Tick bound) {
    // Reject the incomplete residue range to avoid modulo bias and keep the mapping portable.
    const Tick threshold = (Tick{0} - bound) % bound;
    Tick sample;
    do {
        sample = engine();
    } while (sample < threshold);
    return sample % bound;
}

} // namespace

ScheduledFault ScheduledFault::crash(Tick tick, DroneId drone_id) noexcept {
    return {tick, drone_id, FaultKind::crash, 0, 0.0};
}

ScheduledFault ScheduledFault::degradation(Tick tick, DroneId drone_id, Tick duration_ticks,
                                           double limit_scale) noexcept {
    return {tick, drone_id, FaultKind::degradation, duration_ticks, limit_scale};
}

std::vector<ScheduledFault> make_seeded_degradations(const SeededDegradationConfig& config) {
    if (config.drone_count == 0 || config.first_tick == 0 || config.duration_ticks == 0 ||
        config.window_ticks < config.duration_ticks || !valid_scale(config.limit_scale) ||
        config.event_count > (last_tick - config.first_tick) / config.window_ticks) {
        throw std::invalid_argument("invalid seeded degradation configuration");
    }

    std::mt19937_64 engine(config.seed);
    std::vector<ScheduledFault> faults;
    faults.reserve(config.event_count);
    const Tick possible_starts = config.window_ticks - config.duration_ticks + 1;
    Tick window_start = config.first_tick;
    for (std::size_t i = 0; i < config.event_count; ++i) {
        const Tick start = window_start + sample_below(engine, possible_starts);
        const auto drone_id = static_cast<DroneId>(sample_below(engine, config.drone_count));
        faults.push_back(ScheduledFault::degradation(start, drone_id, config.duration_ticks,
                                                     config.limit_scale));
        window_start += config.window_ticks;
    }
    return faults;
}

Simulator::Simulator(Config config, const std::vector<DroneStart>& starts,
                     std::vector<ScheduledFault> faults)
    : config_(config), faults_(std::move(faults)) {
    validate_config(config_);
    if (starts.empty()) {
        throw std::invalid_argument("at least one drone is required");
    }
    validate_schedule(faults_, starts.size());

    states_.reserve(starts.size());
    for (const auto& start : starts) {
        if (!finite_position(start.position) || start.position.z < config_.ground_z_m ||
            !std::isfinite(start.yaw_rad)) {
            throw std::invalid_argument("start requires finite coordinates and yaw at or above ground");
        }
        states_.push_back({states_.size(), start.position, wrap_heading(start.yaw_rad)});
    }
    recovery_ticks_.resize(starts.size());
}

double Simulator::elapsed_seconds() const noexcept {
    return static_cast<double>(tick_) * config_.step_seconds;
}

void Simulator::step(const std::vector<Command>& commands) {
    if (commands.size() != states_.size()) {
        throw std::invalid_argument("one command per drone is required, in ID order");
    }
    for (const auto& command : commands) {
        if (!std::isfinite(command.horizontal_speed_mps) || command.horizontal_speed_mps < 0.0 ||
            !std::isfinite(command.vertical_speed_mps) ||
            (command.heading_rad && !std::isfinite(*command.heading_rad))) {
            throw std::invalid_argument("commands must be finite with nonnegative horizontal speed");
        }
    }
    if (tick_ == last_tick || !std::isfinite(static_cast<double>(tick_ + 1) * config_.step_seconds)) {
        throw std::overflow_error("simulation time overflow");
    }

    const Tick next_tick = tick_ + 1;
    auto next_states = states_;
    auto next_recoveries = recovery_ticks_;
    auto fault_index = next_fault_;
    std::vector<Event> next_events;

    for (auto& state : next_states) {
        const DroneId id = state.id;
        const auto first_fault = fault_index;
        while (fault_index < faults_.size() && faults_[fault_index].tick == next_tick &&
               faults_[fault_index].drone_id == id) {
            ++fault_index;
        }
        if (state.mode == DroneMode::crashed) {
            continue;
        }
        if (first_fault != fault_index && faults_[first_fault].kind == FaultKind::crash) {
            state.mode = DroneMode::crashed;
            state.limit_scale = 0.0;
            state.horizontal_speed_mps = 0.0;
            state.vertical_speed_mps = 0.0;
            next_recoveries[id] = 0;
            next_events.push_back({next_tick, id, EventKind::crashed, state.limit_scale});
            continue;
        }
        if (next_recoveries[id] == next_tick) {
            state.mode = DroneMode::operational;
            state.limit_scale = 1.0;
            next_recoveries[id] = 0;
            next_events.push_back({next_tick, id, EventKind::recovered, state.limit_scale});
        }
        if (first_fault != fault_index) {
            const auto& fault = faults_[first_fault];
            state.mode = DroneMode::degraded;
            state.limit_scale = fault.limit_scale;
            next_recoveries[id] = next_tick + fault.duration_ticks;
            next_events.push_back({next_tick, id, EventKind::degradation_started, state.limit_scale});
        }
        apply_motion(state, commands[id], config_);
    }

    states_.swap(next_states);
    recovery_ticks_.swap(next_recoveries);
    events_.swap(next_events);
    next_fault_ = fault_index;
    tick_ = next_tick;
}

} // namespace fieldfleet::sim
