#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <utility>
#include <vector>

#include "robot_nav/cost_grid.hpp"

// A* over a CostGrid's passable cells, stepping to any of the 8 neighbours but
// never cutting the corner of an impassable cell.
namespace robot_nav {

class AStar {
 public:
  explicit AStar(const CostGrid& grid) : grid_(grid) {}

  // Start and goal on the grid; empty when no path reaches the goal.
  std::vector<Cell> plan(Cell start, Cell goal) const {
    const Search search = searched(start, goal);
    if (!std::isfinite(search.costs[grid_.index(goal)])) {
      return {};
    }
    return trace_back(search.came_from, goal);
  }

  // Each cell's cheapest cost from start, by index; infinite where unreachable.
  std::vector<double> costs_from(Cell start) const {
    return searched(start, std::nullopt).costs;
  }

 private:
  static constexpr int kNoCell = -1;

  // By cell index.
  struct Search {
    std::vector<double> costs;
    std::vector<int> came_from;
  };

  // A* to the goal, else Dijkstra over every cell it can reach.
  Search searched(Cell start, std::optional<Cell> goal) const {
    const size_t cell_count = grid_.width() * grid_.height();
    Search search{std::vector<double>(cell_count,
                                      std::numeric_limits<double>::infinity()),
                  std::vector<int>(cell_count, kNoCell)};
    std::vector<bool> is_settled(cell_count, false);
    using Candidate = std::pair<double, int>;  // estimated total cost, index
    std::priority_queue<Candidate, std::vector<Candidate>, std::greater<>>
        candidates;

    search.costs[grid_.index(start)] = 0.0;
    candidates.push({lowest_cost(start, goal), grid_.index(start)});
    while (!candidates.empty()) {
      const int current = candidates.top().second;
      candidates.pop();
      if (is_settled[current]) {
        continue;  // queued again since, more cheaply
      }
      is_settled[current] = true;
      const Cell cell = grid_.cell(current);
      if (cell == goal) {
        break;
      }
      for (const Cell step : kNeighbourSteps) {
        const Cell next{cell.col + step.col, cell.row + step.row};
        if (!can_step(cell, next)) {
          continue;
        }
        const double cost = search.costs[current] + step_cost(cell, next);
        if (cost < search.costs[grid_.index(next)]) {
          search.costs[grid_.index(next)] = cost;
          search.came_from[grid_.index(next)] = current;
          candidates.push({cost + lowest_cost(next, goal), grid_.index(next)});
        }
      }
    }
    return search;
  }

  // From a cell too near a wall, where teleop or drift can leave the robot, it
  // may only step to one further from the wall.
  bool can_step(Cell from, Cell to) const {
    const bool is_straight = from.col == to.col || from.row == to.row;
    if (grid_.contains(to) && !grid_.is_passable(from)) {
      return grid_.wall_distance_m(to) > grid_.wall_distance_m(from) &&
             (is_straight ||
              (!is_wall({to.col, from.row}) && !is_wall({from.col, to.row})));
    }
    return is_open(to) && (is_straight || (is_open({to.col, from.row}) &&
                                           is_open({from.col, to.row})));
  }

  double step_cost(Cell from, Cell to) const {
    return std::hypot(to.col - from.col, to.row - from.row) *
           grid_.resolution_m() * grid_.cost_per_m(to);
  }

  bool is_wall(Cell cell) const { return grid_.wall_distance_m(cell) == 0.0; }

  bool is_open(Cell cell) const {
    return grid_.contains(cell) && grid_.is_passable(cell);
  }

  // A*'s heuristic: the cost through open space, so never an overestimate.
  // Zero without a goal.
  double lowest_cost(Cell from, std::optional<Cell> to) const {
    if (!to) {
      return 0.0;
    }
    const int d_col = std::abs(to->col - from.col);
    const int d_row = std::abs(to->row - from.row);
    return (std::max(d_col, d_row) +
            (std::sqrt(2.0) - 1.0) * std::min(d_col, d_row)) *
           grid_.resolution_m();
  }

  std::vector<Cell> trace_back(const std::vector<int>& came_from,
                               Cell goal) const {
    std::vector<Cell> path;
    for (int i = grid_.index(goal); i != kNoCell; i = came_from[i]) {
      path.push_back(grid_.cell(i));
    }
    std::reverse(path.begin(), path.end());
    return path;
  }

  const CostGrid& grid_;
};

}  // namespace robot_nav
