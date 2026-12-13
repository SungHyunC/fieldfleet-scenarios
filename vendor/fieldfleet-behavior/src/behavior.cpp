#include <fieldfleet/behavior.hpp>

#include <cmath>
#include <stdexcept>

namespace fieldfleet::behavior {
namespace {

bool finite(Position position) noexcept {
    return std::isfinite(position.x_m) && std::isfinite(position.y_m) && std::isfinite(position.z_m);
}

bool positive(double value) noexcept { return std::isfinite(value) && value > 0.0; }

bool fraction(double value) noexcept { return value >= 0.0 && value <= 1.0; }

bool valid_fault(Fault fault) noexcept {
    return fault == Fault::none || fault == Fault::recoverable || fault == Fault::critical;
}

void preempt_events(Update& update) noexcept {
    for (auto* status : {&update.assignment, &update.completed_survey, &update.request_return}) {
        if (*status == EventStatus::not_applicable) {
            *status = EventStatus::preempted;
        }
    }
}

}  // namespace

Mission::Mission(Config config)
    : config_(config), approach_{config.home.x_m, config.home.y_m, config.home.z_m + config.takeoff_height_m} {
    if (config.drone_id < 0 || !finite(config.home) || !finite(approach_) ||
        !positive(config.takeoff_height_m) || !positive(config.horizontal_tolerance_m) ||
        !positive(config.vertical_tolerance_m) ||
        approach_.z_m - config.home.z_m <= config.vertical_tolerance_m ||
        approach_.z_m - config.vertical_tolerance_m <= config.home.z_m ||
        !fraction(config.low_battery_fraction) || config.low_battery_fraction >= 1.0 ||
        !positive(config.assignment_wait_s) || !positive(config.contingency_wait_s)) {
        throw std::invalid_argument("invalid behavior configuration");
    }
}

void Mission::validate(const Telemetry& telemetry, const Events& events) const {
    if (!std::isfinite(telemetry.time_s) || telemetry.time_s < 0.0 ||
        (last_time_s_ && telemetry.time_s <= *last_time_s_)) {
        throw std::invalid_argument("telemetry time must be finite, nonnegative and strictly increasing");
    }
    if (!finite(telemetry.position) || !std::isfinite(telemetry.yaw_rad) ||
        !fraction(telemetry.battery_fraction) || !valid_fault(telemetry.fault)) {
        throw std::invalid_argument("invalid telemetry pose, battery fraction or fault");
    }
    if (events.assignment && (events.assignment->task_id < 0 || !finite(events.assignment->target) ||
                              events.assignment->target.z_m <= config_.home.z_m)) {
        throw std::invalid_argument("assignment requires a nonnegative task ID and a finite target above home");
    }
    if (events.completed_survey && *events.completed_survey < 0) {
        throw std::invalid_argument("completed survey requires a nonnegative task ID");
    }
}

Update Mission::step(const Telemetry& telemetry, const Events& events) {
    validate(telemetry, events);
    Update update;
    if (events.assignment) {
        update.assignment = EventStatus::not_applicable;
    }
    if (events.completed_survey) {
        update.completed_survey = EventStatus::not_applicable;
    }
    if (events.request_return) {
        update.request_return = EventStatus::not_applicable;
    }

    advance(telemetry, events, update);
    last_time_s_ = telemetry.time_s;
    update.state = state_;
    update.command = command();
    return update;
}

void Mission::advance(const Telemetry& telemetry, const Events& events, Update& update) {
    if (state_ == State::landed || state_ == State::failed) {
        return;
    }
    if (telemetry.fault == Fault::critical) {
        preempt_events(update);
        transition(State::failed, Reason::critical_fault, update);
        return;
    }

    const bool ground_hold = state_ == State::hold && hold_->on_ground;
    if ((state_ == State::idle || ground_hold) && !telemetry.on_ground) {
        preempt_events(update);
        transition(State::failed, Reason::unexpected_liftoff, update);
        return;
    }
    const bool expected_airborne = state_ == State::outbound || state_ == State::survey ||
                                   state_ == State::return_home || (state_ == State::hold && !ground_hold) ||
                                   (state_ == State::takeoff && takeoff_airborne_);
    if (expected_airborne && telemetry.on_ground) {
        preempt_events(update);
        transition(State::failed, Reason::unexpected_touchdown, update);
        return;
    }
    if (state_ == State::takeoff && !telemetry.on_ground) {
        takeoff_airborne_ = true;
    }

    if (events.assignment && used_task_ids_.count(events.assignment->task_id) != 0) {
        update.assignment = EventStatus::already_used;
    }
    const bool returning = state_ == State::return_home || state_ == State::landing ||
                           (state_ == State::hold && hold_->resume == State::return_home);
    if (returning && events.request_return) {
        update.request_return = EventStatus::already_used;
    }
    if (state_ != State::idle && !returning) {
        if (telemetry.battery_fraction <= config_.low_battery_fraction) {
            preempt_events(update);
            start_return(telemetry, Reason::low_battery, update);
            return;
        }
        if (events.request_return) {
            preempt_events(update);
            update.request_return = EventStatus::accepted;
            start_return(telemetry, Reason::return_requested, update);
            return;
        }
    }

    switch (state_) {
        case State::idle:
            accept_assignment(telemetry, events, update);
            return;
        case State::hold:
            advance_hold(telemetry, events, update);
            return;
        case State::return_home:
            if (!telemetry.home_route_available) {
                preempt_events(update);
                enter_hold(telemetry, State::return_home, Reason::home_route_lost, update);
            } else if (at_position(telemetry.position, approach_)) {
                transition(State::landing, Reason::home_approach_reached, update);
            }
            return;
        case State::landing:
            if (telemetry.on_ground) {
                if (at_position(telemetry.position, config_.home)) {
                    transition(State::landed, Reason::touchdown_confirmed, update);
                } else {
                    preempt_events(update);
                    transition(State::failed, Reason::touchdown_away_from_home, update);
                }
            }
            return;
        case State::takeoff:
        case State::outbound:
        case State::survey:
            break;
        case State::landed:
        case State::failed:
            return;
    }

    if (const auto blockage = mission_blockage(telemetry)) {
        preempt_events(update);
        enter_hold(telemetry, state_, *blockage, update);
        return;
    }
    if (state_ == State::takeoff) {
        if (takeoff_airborne_ && telemetry.position.z_m >= approach_.z_m - config_.vertical_tolerance_m) {
            transition(State::outbound, Reason::takeoff_altitude_reached, update);
        }
    } else if (state_ == State::outbound) {
        if (at_position(telemetry.position, active_->target)) {
            transition(State::survey, Reason::survey_target_reached, update);
        }
    } else if (events.completed_survey) {
        if (*events.completed_survey == active_->task_id) {
            update.completed_survey = EventStatus::accepted;
            enter_hold(telemetry, std::nullopt, Reason::survey_completed, update);
        } else {
            update.completed_survey = EventStatus::task_mismatch;
        }
    }
}

void Mission::advance_hold(const Telemetry& telemetry, const Events& events, Update& update) {
    const double elapsed_s = telemetry.time_s - hold_->since_s;
    const auto resume = hold_->resume;
    if (!resume) {
        if (elapsed_s >= config_.assignment_wait_s) {
            preempt_events(update);
            start_return(telemetry, Reason::assignment_wait_expired, update);
        } else {
            accept_assignment(telemetry, events, update);
        }
        return;
    }

    if (elapsed_s >= config_.contingency_wait_s) {
        preempt_events(update);
        if (*resume == State::return_home || (!telemetry.on_ground && !telemetry.home_route_available)) {
            transition(State::failed, Reason::contingency_wait_expired, update);
        } else {
            start_return(telemetry, Reason::contingency_wait_expired, update);
        }
        return;
    }

    const bool ready = *resume == State::return_home ? telemetry.home_route_available : !mission_blockage(telemetry);
    if (ready) {
        transition(*resume, Reason::conditions_restored, update);
    } else if (update.assignment == EventStatus::not_applicable) {
        update.assignment = EventStatus::blocked;
    }
}

void Mission::accept_assignment(const Telemetry& telemetry, const Events& events, Update& update) {
    if (update.assignment != EventStatus::not_applicable) {
        return;
    }
    if (mission_blockage(telemetry) || telemetry.battery_fraction <= config_.low_battery_fraction) {
        update.assignment = EventStatus::blocked;
        return;
    }

    used_task_ids_.insert(events.assignment->task_id);
    active_ = events.assignment;
    const State next = state_ == State::idle ? State::takeoff : State::outbound;
    update.assignment = EventStatus::accepted;
    transition(next, Reason::assignment_accepted, update);
}

void Mission::start_return(const Telemetry& telemetry, Reason reason, Update& update) {
    if (telemetry.on_ground) {
        transition(State::landed, reason, update);
    } else if (telemetry.home_route_available) {
        transition(State::return_home, reason, update);
    } else {
        enter_hold(telemetry, State::return_home, reason, update);
    }
}

void Mission::enter_hold(const Telemetry& telemetry, std::optional<State> resume, Reason reason, Update& update) {
    const Position anchor = hold_ ? hold_->anchor : telemetry.position;
    hold_ = Hold{anchor, telemetry.time_s, telemetry.on_ground, resume};
    if (!resume || *resume == State::return_home) {
        active_.reset();
    }
    transition(State::hold, reason, update);
}

void Mission::transition(State next, Reason reason, Update& update) {
    update.transition = Transition{state_, next, reason};
    state_ = next;
    if (next != State::hold) {
        hold_.reset();
    }
    if (next == State::return_home || next == State::landing || next == State::landed || next == State::failed) {
        active_.reset();
    }
}

std::optional<Reason> Mission::mission_blockage(const Telemetry& telemetry) const noexcept {
    if (telemetry.fault == Fault::recoverable) {
        return Reason::recoverable_fault;
    }
    if (!telemetry.home_route_available) {
        return Reason::home_route_lost;
    }
    if (!telemetry.mission_route_available) {
        return Reason::mission_route_lost;
    }
    return std::nullopt;
}

bool Mission::at_position(Position position, Position target) const noexcept {
    return std::hypot(position.x_m - target.x_m, position.y_m - target.y_m) <= config_.horizontal_tolerance_m &&
           std::abs(position.z_m - target.z_m) <= config_.vertical_tolerance_m;
}

Command Mission::command() const noexcept {
    switch (state_) {
        case State::takeoff: return {Action::climb, approach_, active_->task_id};
        case State::outbound: return {Action::navigate_to_survey, active_->target, active_->task_id};
        case State::survey: return {Action::survey, active_->target, active_->task_id};
        case State::hold:
            if (hold_->on_ground) {
                return {};
            }
            return {Action::hold_position, hold_->anchor, active_ ? std::optional<TaskId>{active_->task_id} : std::nullopt};
        case State::return_home: return {Action::navigate_home, approach_, std::nullopt};
        case State::landing: return {Action::land, config_.home, std::nullopt};
        case State::failed: return {Action::stop, std::nullopt, std::nullopt};
        case State::idle:
        case State::landed: return {};
    }
    return {};
}

const char* to_string(State state) noexcept {
    switch (state) {
        case State::idle: return "idle";
        case State::takeoff: return "takeoff";
        case State::outbound: return "outbound";
        case State::survey: return "survey";
        case State::hold: return "hold";
        case State::return_home: return "return_home";
        case State::landing: return "landing";
        case State::landed: return "landed";
        case State::failed: return "failed";
    }
    return "unknown";
}

const char* to_string(Action action) noexcept {
    switch (action) {
        case Action::standby: return "standby";
        case Action::climb: return "climb";
        case Action::navigate_to_survey: return "navigate_to_survey";
        case Action::survey: return "survey";
        case Action::hold_position: return "hold_position";
        case Action::navigate_home: return "navigate_home";
        case Action::land: return "land";
        case Action::stop: return "stop";
    }
    return "unknown";
}

const char* to_string(Reason reason) noexcept {
    switch (reason) {
        case Reason::assignment_accepted: return "assignment_accepted";
        case Reason::takeoff_altitude_reached: return "takeoff_altitude_reached";
        case Reason::survey_target_reached: return "survey_target_reached";
        case Reason::survey_completed: return "survey_completed";
        case Reason::return_requested: return "return_requested";
        case Reason::low_battery: return "low_battery";
        case Reason::recoverable_fault: return "recoverable_fault";
        case Reason::mission_route_lost: return "mission_route_lost";
        case Reason::home_route_lost: return "home_route_lost";
        case Reason::conditions_restored: return "conditions_restored";
        case Reason::assignment_wait_expired: return "assignment_wait_expired";
        case Reason::contingency_wait_expired: return "contingency_wait_expired";
        case Reason::home_approach_reached: return "home_approach_reached";
        case Reason::touchdown_confirmed: return "touchdown_confirmed";
        case Reason::touchdown_away_from_home: return "touchdown_away_from_home";
        case Reason::unexpected_touchdown: return "unexpected_touchdown";
        case Reason::unexpected_liftoff: return "unexpected_liftoff";
        case Reason::critical_fault: return "critical_fault";
    }
    return "unknown";
}

}  // namespace fieldfleet::behavior
