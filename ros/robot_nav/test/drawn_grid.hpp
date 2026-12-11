#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "robot_nav/cost_grid.hpp"

// The map's cell size, and a robot radius and inflation radius near the
// robot's.
constexpr double kResolutionM = 0.05;
constexpr double kRobotRadiusM = 0.12;
constexpr double kInflationRadiusM = 0.35;

using Drawing = std::vector<std::string>;  // rows, top to bottom

inline Drawing open_drawing(int width, int height) {
  return Drawing(height, std::string(width, '.'));
}

inline void draw(Drawing& rows, robot_nav::Cell cell, char mark) {
  rows[rows.size() - 1 - cell.row][cell.col] = mark;
}

// '#' a wall, '?' unmapped, anything else free; as OccupancyGrid's data.
inline std::vector<int8_t> occupancy_from(const Drawing& rows) {
  std::vector<int8_t> occupancy;
  for (auto row = rows.rbegin(); row != rows.rend(); ++row) {
    for (const char mark : *row) {
      occupancy.push_back(mark == '#' ? 100 : mark == '?' ? -1 : 0);
    }
  }
  return occupancy;
}

inline robot_nav::CostGrid grid_from(
    const Drawing& rows, double robot_radius_m = kRobotRadiusM,
    double inflation_radius_m = kInflationRadiusM) {
  return robot_nav::CostGrid(occupancy_from(rows), rows.front().size(),
                             rows.size(), kResolutionM, robot_radius_m,
                             inflation_radius_m);
}
