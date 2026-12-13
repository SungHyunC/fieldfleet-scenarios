#include <fieldfleet/planner.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace fieldfleet::planner {
namespace {

std::size_t index_of(Cell cell, int width) noexcept {
    return static_cast<std::size_t>(cell.y) * static_cast<std::size_t>(width) +
           static_cast<std::size_t>(cell.x);
}

Cell cell_at(std::size_t index, std::size_t width) noexcept {
    return {static_cast<int>(index % width), static_cast<int>(index / width)};
}

double coordinate(double origin, double cell_size, double offset) noexcept {
    return std::fma(cell_size, offset, origin);
}

bool valid_extent(double origin, double cell_size, int count) noexcept {
    const double end = coordinate(origin, cell_size, count);
    if (!std::isfinite(origin) || !std::isfinite(end)) {
        return false;
    }
    // Reserve enough precision for every center to lie between its rounded edges.
    const double magnitude = std::max(std::abs(origin), std::abs(end));
    const double spacing = std::nextafter(magnitude, std::numeric_limits<double>::infinity()) -
                           magnitude;
    return cell_size / 2.0 > spacing;
}

std::optional<int> axis_cell(double point, double origin, double cell_size, int count) noexcept {
    if (!std::isfinite(point) || point < origin || point >= coordinate(origin, cell_size, count)) {
        return std::nullopt;
    }
    // Search using the actual rounded edges, so values on an edge use the
    // upper-index cell even when a division would round to the lower cell.
    int low = 0;
    int high = count;
    while (high - low > 1) {
        const int middle = low + (high - low) / 2;
        if (point < coordinate(origin, cell_size, middle)) {
            high = middle;
        } else {
            low = middle;
        }
    }
    return low;
}

std::vector<std::size_t> occupancy_prefix(const OccupancyGrid& grid, std::size_t count) {
    std::vector<std::size_t> prefix(count);
    for (int y = 0; y < grid.height(); ++y) {
        std::size_t row_count = 0;
        for (int x = 0; x < grid.width(); ++x) {
            row_count += grid.is_blocked({x, y});
            const auto index = index_of({x, y}, grid.width());
            prefix[index] = row_count;
            if (y > 0) {
                prefix[index] += prefix[index_of({x, y - 1}, grid.width())];
            }
        }
    }
    return prefix;
}

struct StepCounts {
    std::size_t cardinal = 0;
    std::size_t diagonal = 0;

    double length() const noexcept {
        constexpr double sqrt_two = 1.4142135623730950488;
        return std::fma(static_cast<double>(diagonal), sqrt_two, static_cast<double>(cardinal));
    }
};

StepCounts estimate_remaining(Cell cell, Cell goal, Connectivity connectivity) noexcept {
    const auto dx = static_cast<std::size_t>(std::abs(cell.x - goal.x));
    const auto dy = static_cast<std::size_t>(std::abs(cell.y - goal.y));
    if (connectivity == Connectivity::four) {
        return {dx + dy, 0};
    }
    const auto diagonal = std::min(dx, dy);
    return {std::max(dx, dy) - diagonal, diagonal};
}

struct QueueEntry {
    double estimated_total;
    double remaining;
    double travelled;
    std::size_t index;
    StepCounts steps;
};

bool lower_priority(const QueueEntry& lhs, const QueueEntry& rhs) noexcept {
    return std::tie(lhs.estimated_total, lhs.remaining, lhs.index) >
           std::tie(rhs.estimated_total, rhs.remaining, rhs.index);
}

struct SearchCell {
    double distance = std::numeric_limits<double>::infinity();
    std::size_t predecessor = 0;
};

constexpr Cell offsets[] = {
    {1, 0}, {0, 1}, {-1, 0}, {0, -1}, {1, 1}, {-1, 1}, {-1, -1}, {1, -1},
};

}  // namespace

OccupancyGrid::OccupancyGrid(int width, int height, double cell_size_m, WorldPoint origin_m)
    : width_(width), height_(height), cell_size_m_(cell_size_m), origin_m_(origin_m) {
    if (width <= 0 || height <= 0 || !std::isfinite(cell_size_m) || cell_size_m <= 0.0) {
        throw std::invalid_argument("grid dimensions and cell size must be positive and finite");
    }
    if (!valid_extent(origin_m.x_m, cell_size_m, width) ||
        !valid_extent(origin_m.y_m, cell_size_m, height)) {
        throw std::invalid_argument("grid extent must be finite and resolve individual cell centers");
    }
    const auto columns = static_cast<std::size_t>(width);
    const auto rows = static_cast<std::size_t>(height);
    if (columns > blocked_.max_size() / rows) {
        throw std::length_error("grid cell count exceeds storage limits");
    }
    const auto count = columns * rows;
    if (cell_size_m > std::numeric_limits<double>::max() / (2.0 * static_cast<double>(count))) {
        throw std::invalid_argument("a grid path cost could overflow double");
    }
    blocked_.resize(count);
}

bool OccupancyGrid::contains(Cell cell) const noexcept {
    return !blocked_.empty() && cell.x >= 0 && cell.y >= 0 && cell.x < width_ && cell.y < height_;
}

std::optional<Cell> OccupancyGrid::world_to_cell(WorldPoint point) const noexcept {
    if (blocked_.empty()) {
        return std::nullopt;
    }
    const auto x = axis_cell(point.x_m, origin_m_.x_m, cell_size_m_, width_);
    const auto y = axis_cell(point.y_m, origin_m_.y_m, cell_size_m_, height_);
    if (!x || !y) {
        return std::nullopt;
    }
    return Cell{*x, *y};
}

WorldPoint OccupancyGrid::cell_center(Cell cell) const {
    if (!contains(cell)) {
        throw std::out_of_range("cell is outside the grid");
    }
    return {coordinate(origin_m_.x_m, cell_size_m_, cell.x + 0.5),
            coordinate(origin_m_.y_m, cell_size_m_, cell.y + 0.5)};
}

bool OccupancyGrid::is_blocked(Cell cell) const {
    if (!contains(cell)) {
        throw std::out_of_range("cell is outside the grid");
    }
    return blocked_[index_of(cell, width_)] != 0;
}

void OccupancyGrid::set_blocked(Cell cell, bool blocked) {
    if (!contains(cell)) {
        throw std::out_of_range("cell is outside the grid");
    }
    blocked_[index_of(cell, width_)] = static_cast<std::uint8_t>(blocked);
}

void OccupancyGrid::block_rectangle(CellRect rect) {
    if (rect.min.x > rect.max.x || rect.min.y > rect.max.y) {
        throw std::invalid_argument("rectangle minimum must precede its maximum on each axis");
    }
    if (!contains(rect.min) || !contains(rect.max)) {
        throw std::out_of_range("rectangle is outside the grid");
    }
    for (int y = rect.min.y; y <= rect.max.y; ++y) {
        for (int x = rect.min.x; x <= rect.max.x; ++x) {
            blocked_[index_of({x, y}, width_)] = 1;
        }
    }
}

PlanResult plan(const OccupancyGrid& grid, Cell start, Cell goal, PlanOptions options) {
    if (options.clearance_cells < 0 ||
        (options.connectivity != Connectivity::four && options.connectivity != Connectivity::eight)) {
        throw std::invalid_argument("expected four or eight neighbors and nonnegative clearance");
    }
    if (!grid.contains(start)) {
        return {PlanStatus::invalid_start};
    }
    if (!grid.contains(goal)) {
        return {PlanStatus::invalid_goal};
    }

    const int width = grid.width();
    const int height = grid.height();
    const std::size_t count = index_of({width - 1, height - 1}, width) + 1;
    const int radius = options.clearance_cells;
    const auto prefix = radius > 0 ? occupancy_prefix(grid, count) : std::vector<std::size_t>{};
    const auto count_through = [&](int x, int y) {
        return x < 0 || y < 0 ? std::size_t{0} : prefix[index_of({x, y}, width)];
    };
    const auto blocked = [&](Cell cell) {
        if (radius == 0) {
            return grid.is_blocked(cell);
        }
        const int before_x = cell.x - std::min(cell.x, radius) - 1;
        const int before_y = cell.y - std::min(cell.y, radius) - 1;
        const int right = cell.x + std::min(width - 1 - cell.x, radius);
        const int top = cell.y + std::min(height - 1 - cell.y, radius);
        const auto through_top = count_through(right, top) - count_through(before_x, top);
        const auto below_square = count_through(right, before_y) - count_through(before_x, before_y);
        return through_top > below_square;
    };
    if (blocked(start)) {
        return {PlanStatus::blocked_start};
    }
    if (blocked(goal)) {
        return {PlanStatus::blocked_goal};
    }
    if (start == goal) {
        return {PlanStatus::found, {start}, 0.0};
    }

    const auto start_index = index_of(start, width);
    const auto goal_index = index_of(goal, width);
    const int move_count = options.connectivity == Connectivity::four ? 4 : 8;
    std::vector<SearchCell> search(count);
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, decltype(&lower_priority)> open(
        &lower_priority);

    const auto enqueue = [&](Cell cell, std::size_t index, StepCounts steps, double travelled) {
        const auto remaining = estimate_remaining(cell, goal, options.connectivity);
        const StepCounts total{steps.cardinal + remaining.cardinal, steps.diagonal + remaining.diagonal};
        open.push({total.length(), remaining.length(), travelled, index, steps});
    };
    search[start_index].distance = 0.0;
    enqueue(start, start_index, {}, 0.0);

    while (!open.empty()) {
        const auto entry = open.top();
        open.pop();
        if (entry.travelled != search[entry.index].distance) {
            continue;
        }
        if (entry.index == goal_index) {
            std::vector<Cell> path;
            for (auto index = goal_index; index != start_index; index = search[index].predecessor) {
                path.push_back(cell_at(index, static_cast<std::size_t>(width)));
            }
            path.push_back(start);
            std::reverse(path.begin(), path.end());
            return {PlanStatus::found, std::move(path), entry.travelled * grid.cell_size_m()};
        }

        const Cell current = cell_at(entry.index, static_cast<std::size_t>(width));
        for (int move = 0; move < move_count; ++move) {
            const Cell delta = offsets[move];
            const Cell next{current.x + delta.x, current.y + delta.y};
            if (!grid.contains(next) || blocked(next)) {
                continue;
            }
            const bool diagonal = delta.x != 0 && delta.y != 0;
            if (diagonal && (blocked({current.x, next.y}) || blocked({next.x, current.y}))) {
                continue;
            }

            auto steps = entry.steps;
            if (diagonal) {
                ++steps.diagonal;
            } else {
                ++steps.cardinal;
            }
            const auto distance = steps.length();
            const auto index = index_of(next, width);
            if (distance < search[index].distance) {
                search[index] = {distance, entry.index};
                enqueue(next, index, steps, distance);
            }
        }
    }
    return {PlanStatus::unreachable};
}

PlanResult plan_world(const OccupancyGrid& grid, WorldPoint start, WorldPoint goal, PlanOptions options) {
    constexpr Cell outside{-1, -1};
    return plan(grid, grid.world_to_cell(start).value_or(outside),
                grid.world_to_cell(goal).value_or(outside), options);
}

}  // namespace fieldfleet::planner
