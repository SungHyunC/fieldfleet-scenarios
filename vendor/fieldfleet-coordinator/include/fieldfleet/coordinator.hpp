#ifndef FIELDFLEET_COORDINATOR_HPP
#define FIELDFLEET_COORDINATOR_HPP

#include <cstddef>
#include <optional>
#include <vector>

namespace fieldfleet::coordinator {

using DroneId = int;
using TaskId = int;

// Local Cartesian metres. x is east, y is north, and z is up.
struct Point3 {
    double x{};
    double y{};
    double z{};
};

struct Cell {
    int column{};
    int row{};
};

struct GridSpec {
    int columns{};
    int rows{};
    double cell_size_m{};
    Point3 origin_m; // Southwest corner on the survey plane.
    std::vector<Cell> excluded_cells;
};

struct Task {
    TaskId id{};
    Cell cell;
    Point3 center_m;
};

enum class TaskStatus { pending, assigned, completed };

struct TaskState {
    TaskStatus status{TaskStatus::pending};
    std::optional<DroneId> assignee; // Present only while assigned.
};

struct Coverage {
    std::size_t pending{};
    std::size_t assigned{};
    std::size_t completed{};

    std::size_t total() const noexcept { return pending + assigned + completed; }
};

enum class CompletionResult { completed, already_completed, stale_assignment };

struct DronePosition {
    DroneId drone{};
    Point3 position_m;
};

struct SeparationPair {
    DroneId first{};
    DroneId second{};
    double distance_m{};
};

struct SeparationReport {
    std::size_t active_drones{};
    std::size_t sampled_active_drones{};
    std::optional<SeparationPair> minimum;
    std::vector<SeparationPair> alerts;
};

class SurveyCoordinator {
public:
    // Each non-excluded cell becomes one task. IDs are contiguous in row-major order.
    // Drone IDs 0 through drone_count - 1 start active. Zero drones is valid.
    // Throws std::invalid_argument for invalid dimensions, geometry, cells or count.
    SurveyCoordinator(const GridSpec& grid, int drone_count);

    // All ID-taking operations throw std::out_of_range for unknown IDs.
    int drone_count() const noexcept;
    bool is_active(DroneId drone) const;
    const std::vector<Task>& tasks() const noexcept;
    const Task& task(TaskId id) const;
    TaskState task_state(TaskId id) const;
    Coverage coverage() const noexcept;
    std::vector<TaskId> pending_tasks() const;
    std::vector<TaskId> assigned_tasks(DroneId drone) const;

    // Only the current owner can complete an assigned task.
    CompletionResult complete_task(DroneId drone, TaskId id);

    // Redistributes unfinished work. Returns false if the drone already failed.
    // Failure is permanent for this instance. Unowned work is pending without survivors.
    bool fail_drone(DroneId drone);

    // Compares sampled active drones using 3D Euclidean distance. Alerts are strict
    // (< threshold_m). Pair IDs are ascending and ties use the lexicographically first pair.
    // Unknown IDs throw std::out_of_range. Duplicate samples, non-finite positions or
    // thresholds, and negative thresholds throw std::invalid_argument.
    SeparationReport check_separation(const std::vector<DronePosition>& positions,
                                      double threshold_m) const;

private:
    void redistribute(std::optional<DroneId> failed_drone);
    std::size_t drone_index(DroneId drone) const;
    std::size_t task_index(TaskId id) const;

    std::vector<Task> tasks_;
    std::vector<TaskState> states_;
    std::vector<bool> active_;
};

} // namespace fieldfleet::coordinator

#endif // FIELDFLEET_COORDINATOR_HPP
