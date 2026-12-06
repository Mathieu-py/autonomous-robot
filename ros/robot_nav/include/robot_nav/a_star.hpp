#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

#include "robot_nav/cost_grid.hpp"

// A*: the cheapest path between two cells of a CostGrid, through passable
// cells, stepping to any of the 8 neighbours but never cutting the corner of
// an impassable cell. No ROS.
namespace robot_nav {

class AStar {
 public:
  explicit AStar(const CostGrid& grid) : grid_(grid) {}

  // Start and goal on the grid; empty when no path reaches the goal.
  std::vector<Cell> plan(Cell start, Cell goal) const {
    const size_t cell_count = grid_.width() * grid_.height();
    std::vector<double> cost_from_start(
        cell_count, std::numeric_limits<double>::infinity());
    std::vector<int> came_from(cell_count, kNone);
    std::vector<bool> is_settled(cell_count, false);
    using Candidate = std::pair<double, int>;  // estimated total cost, index
    std::priority_queue<Candidate, std::vector<Candidate>, std::greater<>>
        candidates;

    cost_from_start[grid_.index(start)] = 0.0;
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
        return trace_back(came_from, goal);
      }
      for (const Cell step : kSteps) {
        const Cell next{cell.col + step.col, cell.row + step.row};
        if (!can_step(cell, next)) {
          continue;
        }
        const double step_m =
            std::hypot(step.col, step.row) * grid_.resolution_m();
        const double cost =
            cost_from_start[current] + step_m * grid_.cost_per_m(next);
        if (cost < cost_from_start[grid_.index(next)]) {
          cost_from_start[grid_.index(next)] = cost;
          came_from[grid_.index(next)] = current;
          candidates.push({cost + lowest_cost(next, goal), grid_.index(next)});
        }
      }
    }
    return {};
  }

 private:
  static constexpr int kNone = -1;
  static constexpr std::array<Cell, 8> kSteps{
      {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}}};

  // Onto a passable cell, and diagonally only past two passable ones; or,
  // from a cell too near a wall, where teleop or drift left the robot, onto
  // one further from it, never past a wall's corner. Climbing only outward,
  // a path can't use that to go back in.
  bool can_step(Cell from, Cell to) const {
    const bool is_straight = from.col == to.col || from.row == to.row;
    if (grid_.contains(to) && !grid_.is_passable(from)) {
      return grid_.wall_distance_m(to) > grid_.wall_distance_m(from) &&
             (is_straight || (!is_wall({to.col, from.row}) &&
                              !is_wall({from.col, to.row})));
    }
    return is_open(to) && (is_straight || (is_open({to.col, from.row}) &&
                                           is_open({from.col, to.row})));
  }

  bool is_wall(Cell cell) const { return grid_.wall_distance_m(cell) == 0.0; }

  bool is_open(Cell cell) const {
    return grid_.contains(cell) && grid_.is_passable(cell);
  }

  // The 8-neighbour distance through open space: never more than the cost.
  double lowest_cost(Cell from, Cell to) const {
    const int d_col = std::abs(to.col - from.col);
    const int d_row = std::abs(to.row - from.row);
    return (std::max(d_col, d_row) +
            (std::sqrt(2.0) - 1.0) * std::min(d_col, d_row)) *
           grid_.resolution_m();
  }

  std::vector<Cell> trace_back(const std::vector<int>& came_from,
                               Cell goal) const {
    std::vector<Cell> path;
    for (int i = grid_.index(goal); i != kNone; i = came_from[i]) {
      path.push_back(grid_.cell(i));
    }
    std::reverse(path.begin(), path.end());
    return path;
  }

  const CostGrid& grid_;
};

}  // namespace robot_nav
