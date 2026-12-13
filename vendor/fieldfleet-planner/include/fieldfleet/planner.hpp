#ifndef FIELDFLEET_PLANNER_HPP
#define FIELDFLEET_PLANNER_HPP

#include <cstdint>
#include <optional>
#include <vector>

namespace fieldfleet::planner {

// Zero-based indices, increasing east (x) and north (y).
struct Cell {
    int x;
    int y;
};

constexpr bool operator==(Cell lhs, Cell rhs) noexcept {
    return lhs.x == rhs.x && lhs.y == rhs.y;
}

constexpr bool operator!=(Cell lhs, Cell rhs) noexcept {
    return !(lhs == rhs);
}

struct WorldPoint {
    double x_m;
    double y_m;
};

// Inclusive at both ends, including a single cell when min == max.
struct CellRect {
    Cell min;
    Cell max;
};

class OccupancyGrid {
public:
    // The origin is the southwest corner of cell (0, 0). The grid starts free.
    // Throws std::invalid_argument for invalid dimensions, scale or world extent.
    OccupancyGrid(int width, int height, double cell_size_m = 1.0,
                  WorldPoint origin_m = {0.0, 0.0});

    int width() const noexcept { return width_; }
    int height() const noexcept { return height_; }
    double cell_size_m() const noexcept { return cell_size_m_; }
    WorldPoint origin_m() const noexcept { return origin_m_; }
    bool contains(Cell cell) const noexcept;

    // Returns nullopt outside the half-open world extent or for non-finite input.
    std::optional<Cell> world_to_cell(WorldPoint point) const noexcept;
    // Throws std::out_of_range for a cell outside the grid.
    WorldPoint cell_center(Cell cell) const;

    // Cell access throws std::out_of_range outside the grid.
    bool is_blocked(Cell cell) const;
    void set_blocked(Cell cell, bool blocked = true);
    // Throws std::invalid_argument for inverted bounds and std::out_of_range
    // for a rectangle extending outside the grid. Both checks precede mutation.
    void block_rectangle(CellRect rect);

private:
    std::vector<std::uint8_t> blocked_;
    int width_;
    int height_;
    double cell_size_m_;
    WorldPoint origin_m_;
};

enum class Connectivity { four, eight };

struct PlanOptions {
    Connectivity connectivity = Connectivity::eight;
    // Block cells within this Chebyshev distance of a blocked cell. The grid
    // boundary clips inflation. Negative clearance throws std::invalid_argument.
    int clearance_cells = 0;
};

enum class PlanStatus {
    found,
    invalid_start,
    invalid_goal,
    blocked_start,
    blocked_goal,
    unreachable,
};

struct PlanResult {
    PlanStatus status = PlanStatus::unreachable;
    std::vector<Cell> path{};        // Includes both endpoints on success.
    std::optional<double> cost_m{};  // Sum of center-to-center step lengths.
};

// Validates start bounds, goal bounds, start occupancy, then goal occupancy.
// For any failure status, path is empty and cost_m is nullopt. An unsupported
// connectivity value or negative clearance throws std::invalid_argument.
PlanResult plan(const OccupancyGrid& grid, Cell start, Cell goal, PlanOptions options = {});

// Snaps world points to containing cells. Returned path and cost use cell centers.
PlanResult plan_world(const OccupancyGrid& grid, WorldPoint start, WorldPoint goal,
                      PlanOptions options = {});

}  // namespace fieldfleet::planner

#endif  // FIELDFLEET_PLANNER_HPP
