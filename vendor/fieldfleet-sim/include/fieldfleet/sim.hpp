#ifndef FIELDFLEET_SIM_HPP_INCLUDED
#define FIELDFLEET_SIM_HPP_INCLUDED

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace fieldfleet::sim {

using Tick = std::uint64_t;
using DroneId = std::size_t;

inline constexpr double pi = 3.14159265358979323846;

// Local Cartesian metres, with x east, y north and z up.
struct Position {
    double x{};
    double y{};
    double z{};
};

struct DroneStart {
    Position position{};
    double yaw_rad{}; // Counterclockwise from +x.
};

struct Limits {
    double horizontal_speed_mps{10.0};
    double yaw_rate_rad_per_sec{pi};
    double vertical_speed_mps{3.0};
};

struct Config {
    double step_seconds{0.25};
    Limits limits{};
    double ground_z_m{};
};

// One command per drone in ID order. A missing heading retains the current yaw.
struct Command {
    double horizontal_speed_mps{};
    std::optional<double> heading_rad{};
    double vertical_speed_mps{}; // Negative values request descent.
};

enum class DroneMode { operational, degraded, crashed };

struct DroneState {
    DroneId id{};
    Position position{};
    double yaw_rad{}; // Normalized to [-pi, pi).
    double horizontal_speed_mps{};
    double vertical_speed_mps{};
    DroneMode mode{DroneMode::operational};
    double limit_scale{1.0};
};

enum class FaultKind { crash, degradation };

struct ScheduledFault {
    Tick tick{};
    DroneId drone_id{};
    FaultKind kind{};
    Tick duration_ticks{};
    double limit_scale{};

    static ScheduledFault crash(Tick tick, DroneId drone_id) noexcept;
    static ScheduledFault degradation(Tick tick, DroneId drone_id, Tick duration_ticks,
                                      double limit_scale) noexcept;
};

enum class EventKind { crashed, degradation_started, recovered };

struct Event {
    Tick tick{};
    DroneId drone_id{};
    EventKind kind{};
    double limit_scale{}; // After the transition: 0 for a crash, 1 for recovery.
};

// Each consecutive window contains one degradation with a seeded start tick and drone ID.
struct SeededDegradationConfig {
    std::uint64_t seed{};
    std::size_t drone_count{};
    Tick first_tick{1};
    Tick window_ticks{10};
    std::size_t event_count{};
    Tick duration_ticks{2};
    double limit_scale{0.5};
};

// Returns a schedule for explicit inspection or editing before construction.
// Throws std::invalid_argument for invalid settings.
std::vector<ScheduledFault> make_seeded_degradations(const SeededDegradationConfig& config);

class Simulator {
public:
    // Initial state is tick 0. Input order assigns contiguous IDs starting at 0.
    // Throws std::invalid_argument for invalid configuration, starts or schedule.
    Simulator(Config config, const std::vector<DroneStart>& starts,
              std::vector<ScheduledFault> faults = {});

    // Advances one tick, applying its scheduled faults before motion.
    // Throws std::invalid_argument for invalid commands or std::overflow_error
    // for time/position overflow. A rejected step leaves the snapshot unchanged.
    void step(const std::vector<Command>& commands);

    Tick tick() const noexcept { return tick_; }
    double elapsed_seconds() const noexcept;

    // Views of the current snapshot. Element references expire on a successful step.
    const std::vector<DroneState>& states() const noexcept { return states_; }
    const std::vector<Event>& events() const noexcept { return events_; }

private:
    Config config_;
    std::vector<ScheduledFault> faults_;
    std::vector<DroneState> states_;
    std::vector<Tick> recovery_ticks_;
    std::vector<Event> events_;
    Tick tick_{};
    std::size_t next_fault_{};
};

} // namespace fieldfleet::sim

#endif // FIELDFLEET_SIM_HPP_INCLUDED
