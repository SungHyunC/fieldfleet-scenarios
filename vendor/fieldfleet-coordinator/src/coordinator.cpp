#include <fieldfleet/coordinator.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace fieldfleet::coordinator {
namespace {

bool is_finite(Point3 point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

double distance_between(Point3 a, Point3 b) {
    const Point3 difference{a.x - b.x, a.y - b.y, a.z - b.z};
    // An overflowing component already exceeds the representable distance range.
    if (!is_finite(difference)) {
        return std::numeric_limits<double>::infinity();
    }
    return std::hypot(difference.x, difference.y, difference.z);
}

std::vector<double> axis_centers(int count, double cell_size, double origin) {
    const double upper_edge = std::fma(static_cast<double>(count), cell_size, origin);
    if (!std::isfinite(upper_edge) || upper_edge <= origin) {
        throw std::invalid_argument("grid edge is outside the representable range");
    }

    std::vector<double> centers;
    centers.reserve(static_cast<std::size_t>(count));
    double previous = origin;
    for (int index = 0; index < count; ++index) {
        const double center = std::fma(static_cast<double>(index) + 0.5, cell_size, origin);
        if (center <= previous || center >= upper_edge) {
            throw std::invalid_argument("grid centers are outside the representable range");
        }
        centers.push_back(center);
        previous = center;
    }
    return centers;
}

} // namespace

SurveyCoordinator::SurveyCoordinator(const GridSpec& grid, int drone_count) {
    if (grid.columns <= 0 || grid.rows <= 0 ||
        grid.columns > std::numeric_limits<int>::max() / grid.rows) {
        throw std::invalid_argument("grid dimensions must be positive and fit the task ID range");
    }
    if (!std::isfinite(grid.cell_size_m) || grid.cell_size_m <= 0 || !is_finite(grid.origin_m)) {
        throw std::invalid_argument("grid requires a positive finite cell size and finite origin");
    }
    if (drone_count < 0) {
        throw std::invalid_argument("drone count must be nonnegative");
    }
    for (const Cell cell : grid.excluded_cells) {
        if (cell.column < 0 || cell.column >= grid.columns || cell.row < 0 || cell.row >= grid.rows) {
            throw std::invalid_argument("excluded cell is outside the grid");
        }
    }

    const auto x_centers = axis_centers(grid.columns, grid.cell_size_m, grid.origin_m.x);
    const auto y_centers = axis_centers(grid.rows, grid.cell_size_m, grid.origin_m.y);
    const auto cell_count = static_cast<std::size_t>(grid.columns * grid.rows);
    std::vector<bool> excluded(cell_count);
    for (const Cell cell : grid.excluded_cells) {
        excluded[static_cast<std::size_t>(cell.row * grid.columns + cell.column)] = true;
    }

    const auto exclusion_count = static_cast<std::size_t>(std::count(excluded.begin(), excluded.end(), true));
    tasks_.reserve(cell_count - exclusion_count);
    std::size_t cell_index = 0;
    for (int row = 0; row < grid.rows; ++row) {
        for (int column = 0; column < grid.columns; ++column, ++cell_index) {
            if (!excluded[cell_index]) {
                const Point3 center{x_centers[static_cast<std::size_t>(column)],
                                    y_centers[static_cast<std::size_t>(row)],
                                    grid.origin_m.z};
                tasks_.push_back({static_cast<TaskId>(tasks_.size()), {column, row}, center});
            }
        }
    }

    states_.resize(tasks_.size());
    active_.assign(static_cast<std::size_t>(drone_count), true);
    redistribute(std::nullopt);
}

int SurveyCoordinator::drone_count() const noexcept {
    return static_cast<int>(active_.size());
}

bool SurveyCoordinator::is_active(DroneId drone) const {
    return active_[drone_index(drone)];
}

const std::vector<Task>& SurveyCoordinator::tasks() const noexcept {
    return tasks_;
}

const Task& SurveyCoordinator::task(TaskId id) const {
    return tasks_[task_index(id)];
}

TaskState SurveyCoordinator::task_state(TaskId id) const {
    return states_[task_index(id)];
}

Coverage SurveyCoordinator::coverage() const noexcept {
    Coverage counts;
    for (const TaskState& state : states_) {
        switch (state.status) {
        case TaskStatus::pending:
            ++counts.pending;
            break;
        case TaskStatus::assigned:
            ++counts.assigned;
            break;
        case TaskStatus::completed:
            ++counts.completed;
            break;
        }
    }
    return counts;
}

std::vector<TaskId> SurveyCoordinator::pending_tasks() const {
    std::vector<TaskId> pending;
    for (std::size_t index = 0; index < states_.size(); ++index) {
        if (states_[index].status == TaskStatus::pending) {
            pending.push_back(static_cast<TaskId>(index));
        }
    }
    return pending;
}

std::vector<TaskId> SurveyCoordinator::assigned_tasks(DroneId drone) const {
    drone_index(drone);
    std::vector<TaskId> assigned;
    for (std::size_t index = 0; index < states_.size(); ++index) {
        if (states_[index].assignee == drone) {
            assigned.push_back(static_cast<TaskId>(index));
        }
    }
    return assigned;
}

CompletionResult SurveyCoordinator::complete_task(DroneId drone, TaskId id) {
    drone_index(drone);
    auto& state = states_[task_index(id)];
    if (state.status == TaskStatus::completed) {
        return CompletionResult::already_completed;
    }
    if (state.assignee != drone) {
        return CompletionResult::stale_assignment;
    }
    state = {TaskStatus::completed, std::nullopt};
    return CompletionResult::completed;
}

bool SurveyCoordinator::fail_drone(DroneId drone) {
    const auto index = drone_index(drone);
    if (!active_[index]) {
        return false;
    }
    redistribute(drone);
    active_[index] = false;
    return true;
}

void SurveyCoordinator::redistribute(std::optional<DroneId> failed_drone) {
    std::vector<std::size_t> loads(active_.size());
    for (const TaskState& state : states_) {
        if (state.assignee) {
            ++loads[static_cast<std::size_t>(*state.assignee)];
        }
    }

    // A pair orders first by unfinished task count, then by drone ID.
    using Load = std::pair<std::size_t, DroneId>;
    std::vector<Load> survivors;
    survivors.reserve(active_.size());
    for (DroneId drone = 0; drone < drone_count(); ++drone) {
        const auto index = static_cast<std::size_t>(drone);
        if (active_[index] && failed_drone != drone) {
            survivors.emplace_back(loads[index], drone);
        }
    }

    std::priority_queue<Load, std::vector<Load>, std::greater<Load>> queue(
        std::greater<Load>{}, std::move(survivors));
    for (TaskState& state : states_) {
        const bool orphaned = failed_drone && state.assignee == failed_drone;
        if (state.status != TaskStatus::pending && !orphaned) {
            continue;
        }
        if (queue.empty()) {
            state = {};
            continue;
        }
        const auto [load, drone] = queue.top();
        queue.pop();
        queue.emplace(load + 1, drone);
        state = {TaskStatus::assigned, drone};
    }
}

SeparationReport SurveyCoordinator::check_separation(const std::vector<DronePosition>& positions,
                                                     double threshold_m) const {
    if (!std::isfinite(threshold_m) || threshold_m < 0) {
        throw std::invalid_argument("separation threshold must be finite and nonnegative");
    }

    auto samples = positions;
    const auto by_id = [](const DronePosition& lhs, const DronePosition& rhs) {
        return lhs.drone < rhs.drone;
    };
    std::sort(samples.begin(), samples.end(), by_id);
    std::optional<DroneId> previous;
    for (const DronePosition& sample : samples) {
        drone_index(sample.drone);
        if (previous == sample.drone || !is_finite(sample.position_m)) {
            throw std::invalid_argument("position samples must have unique IDs and finite coordinates");
        }
        previous = sample.drone;
    }
    samples.erase(std::remove_if(samples.begin(), samples.end(), [this](const DronePosition& sample) {
                      return !active_[static_cast<std::size_t>(sample.drone)];
                  }),
                  samples.end());

    SeparationReport report;
    report.active_drones = static_cast<std::size_t>(std::count(active_.begin(), active_.end(), true));
    report.sampled_active_drones = samples.size();
    for (std::size_t first = 0; first < samples.size(); ++first) {
        for (std::size_t second = first + 1; second < samples.size(); ++second) {
            const double distance = distance_between(samples[first].position_m, samples[second].position_m);
            const SeparationPair pair{samples[first].drone, samples[second].drone, distance};
            if (!report.minimum || distance < report.minimum->distance_m) {
                report.minimum = pair;
            }
            if (distance < threshold_m) {
                report.alerts.push_back(pair);
            }
        }
    }
    return report;
}

std::size_t SurveyCoordinator::drone_index(DroneId drone) const {
    if (drone < 0 || drone >= drone_count()) {
        throw std::out_of_range("unknown drone ID");
    }
    return static_cast<std::size_t>(drone);
}

std::size_t SurveyCoordinator::task_index(TaskId id) const {
    if (id < 0 || static_cast<std::size_t>(id) >= tasks_.size()) {
        throw std::out_of_range("unknown task ID");
    }
    return static_cast<std::size_t>(id);
}

} // namespace fieldfleet::coordinator
