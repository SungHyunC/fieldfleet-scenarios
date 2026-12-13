#ifndef FIELDFLEET_BEHAVIOR_HPP_INCLUDED
#define FIELDFLEET_BEHAVIOR_HPP_INCLUDED

#include <optional>
#include <set>

namespace fieldfleet::behavior {

using DroneId = int;
using TaskId = int;

// Local Cartesian coordinates in metres: x east, y north, z up.
struct Position {
    double x_m = 0.0;
    double y_m = 0.0;
    double z_m = 0.0;
};

enum class State { idle, takeoff, outbound, survey, hold, return_home, landing, landed, failed };
enum class Fault { none, recoverable, critical };
enum class Action { standby, climb, navigate_to_survey, survey, hold_position, navigate_home, land, stop };

enum class Reason {
    assignment_accepted,
    takeoff_altitude_reached,
    survey_target_reached,
    survey_completed,
    return_requested,
    low_battery,
    recoverable_fault,
    mission_route_lost,
    home_route_lost,
    conditions_restored,
    assignment_wait_expired,
    contingency_wait_expired,
    home_approach_reached,
    touchdown_confirmed,
    touchdown_away_from_home,
    unexpected_touchdown,
    unexpected_liftoff,
    critical_fault
};

enum class EventStatus { absent, accepted, already_used, not_applicable, blocked, task_mismatch, preempted };

struct Config {
    DroneId drone_id = 0;
    Position home;
    double takeoff_height_m = 10.0;  // Above home.z_m. Also defines the home approach altitude.
    double horizontal_tolerance_m = 0.5;
    double vertical_tolerance_m = 0.5;
    double low_battery_fraction = 0.2;
    double assignment_wait_s = 10.0;
    double contingency_wait_s = 5.0;
};

struct Assignment {
    TaskId task_id = 0;
    Position target;
};

struct Telemetry {
    double time_s = 0.0;  // Nonnegative and strictly increasing per vehicle.
    Position position;
    double yaw_rad = 0.0;  // Counterclockwise from east. No heading guard is applied.
    bool on_ground = true;
    double battery_fraction = 1.0;
    bool mission_route_available = true;  // To the active or offered task.
    bool home_route_available = true;     // To the configured home approach.
    Fault fault = Fault::none;
};

struct Events {
    std::optional<Assignment> assignment;
    std::optional<TaskId> completed_survey;  // The ID of the survey being completed.
    bool request_return = false;
};

struct Command {
    Action action = Action::standby;
    std::optional<Position> target;
    std::optional<TaskId> task_id;
};

struct Transition {
    State from;
    State to;
    Reason reason;
};

struct Update {
    State state = State::idle;
    Command command;
    std::optional<Transition> transition;
    EventStatus assignment = EventStatus::absent;
    EventStatus completed_survey = EventStatus::absent;
    EventStatus request_return = EventStatus::absent;
};

// One instance per simulated vehicle and sortie. An update has at most one transition.
class Mission {
public:
    explicit Mission(Config config);

    DroneId drone_id() const noexcept { return config_.drone_id; }
    State state() const noexcept { return state_; }
    Command command() const noexcept;

    // Throws std::invalid_argument for malformed input, leaving the instance unchanged.
    Update step(const Telemetry& telemetry, const Events& events = {});

private:
    struct Hold {
        Position anchor;
        double since_s;
        bool on_ground;
        std::optional<State> resume;  // Empty means waiting for another assignment.
    };

    void validate(const Telemetry& telemetry, const Events& events) const;
    void advance(const Telemetry& telemetry, const Events& events, Update& update);
    void advance_hold(const Telemetry& telemetry, const Events& events, Update& update);
    void accept_assignment(const Telemetry& telemetry, const Events& events, Update& update);
    void start_return(const Telemetry& telemetry, Reason reason, Update& update);
    void enter_hold(const Telemetry& telemetry, std::optional<State> resume, Reason reason, Update& update);
    void transition(State next, Reason reason, Update& update);

    std::optional<Reason> mission_blockage(const Telemetry& telemetry) const noexcept;
    bool at_position(Position position, Position target) const noexcept;

    Config config_;
    Position approach_;
    State state_ = State::idle;
    std::optional<double> last_time_s_;
    std::optional<Assignment> active_;
    std::optional<Hold> hold_;
    std::set<TaskId> used_task_ids_;
    bool takeoff_airborne_ = false;
};

const char* to_string(State state) noexcept;
const char* to_string(Action action) noexcept;
const char* to_string(Reason reason) noexcept;

}  // namespace fieldfleet::behavior

#endif  // FIELDFLEET_BEHAVIOR_HPP_INCLUDED
