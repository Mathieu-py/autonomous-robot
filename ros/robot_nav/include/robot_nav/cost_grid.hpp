#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "robot_nav/geometry.hpp"

// Each map cell's cost per metre. Cells within the robot's radius of a wall or
// unmapped cell are impassable; those within the inflation radius cost more.
namespace robot_nav {

struct Cell {
  int col;
  int row;
  bool operator==(const Cell&) const = default;
};

inline constexpr std::array<Cell, 4> kStraightNeighbourSteps{
    {{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
inline constexpr std::array<Cell, 8> kNeighbourSteps{
    {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}}};

// Where an unrotated grid lies on the floor; the origin is its first cell's
// corner.
struct GridPlacement {
  double origin_x_m;
  double origin_y_m;
  double resolution_m;

  Cell cell_at(const Point2d& point) const {
    return {
        static_cast<int>(std::floor((point.x_m - origin_x_m) / resolution_m)),
        static_cast<int>(std::floor((point.y_m - origin_y_m) / resolution_m))};
  }

  Point2d centre_of(Cell cell) const {
    return {origin_x_m + (cell.col + 0.5) * resolution_m,
            origin_y_m + (cell.row + 0.5) * resolution_m};
  }
};

// Occupancy as nav_msgs/OccupancyGrid's data: -1 for unmapped, else percent
// occupied. Walls from this percent, as map_server's occupied_thresh.
inline constexpr int kWallOccupancyPercent = 65;

inline bool is_unmapped(int8_t occupancy) { return occupancy < 0; }
inline bool is_free(int8_t occupancy) {
  return occupancy >= 0 && occupancy < kWallOccupancyPercent;
}

class CostGrid {
 public:
  // The extra cost at the robot's radius from a wall; open space costs 1.
  static constexpr double kMaxWallPenalty = 4.0;

  // occupancy's rows from the bottom.
  CostGrid(const std::vector<int8_t>& occupancy, int width, int height,
           double resolution_m, double robot_radius_m,
           double inflation_radius_m)
      : width_(width),
        height_(height),
        resolution_m_(resolution_m),
        robot_radius_m_(robot_radius_m),
        inflation_radius_m_(inflation_radius_m),
        wall_distance_m_(occupancy.size(),
                         std::numeric_limits<double>::infinity()) {
    for (int i = 0; i < width * height; ++i) {
      if (!is_free(occupancy[i])) {
        spread_wall_distance(cell(i));
      }
    }
  }

  int width() const { return width_; }
  int height() const { return height_; }
  double resolution_m() const { return resolution_m_; }
  int index(Cell cell) const { return cell.row * width_ + cell.col; }
  Cell cell(int index) const { return {index % width_, index / width_}; }

  bool contains(Cell cell) const {
    return cell.col >= 0 && cell.col < width_ && cell.row >= 0 &&
           cell.row < height_;
  }

  bool is_passable(Cell cell) const {
    return wall_distance_m(cell) >= robot_radius_m_;
  }

  // To the nearest wall or unmapped cell, centre to centre; infinite past
  // the inflation radius.
  double wall_distance_m(Cell cell) const {
    return wall_distance_m_[index(cell)];
  }

  double cost_per_m(Cell cell) const {
    const double closeness = (inflation_radius_m_ - wall_distance_m(cell)) /
                             (inflation_radius_m_ - robot_radius_m_);
    return 1.0 + kMaxWallPenalty * std::clamp(closeness, 0.0, 1.0);
  }

 private:
  void spread_wall_distance(Cell wall) {
    const int reach =
        static_cast<int>(std::ceil(inflation_radius_m_ / resolution_m_));
    for (int d_row = -reach; d_row <= reach; ++d_row) {
      for (int d_col = -reach; d_col <= reach; ++d_col) {
        const Cell nearby{wall.col + d_col, wall.row + d_row};
        if (!contains(nearby)) {
          continue;
        }
        double& nearest_m = wall_distance_m_[index(nearby)];
        nearest_m =
            std::min(nearest_m, std::hypot(d_col, d_row) * resolution_m_);
      }
    }
  }

  int width_;
  int height_;
  double resolution_m_;
  double robot_radius_m_;
  double inflation_radius_m_;
  std::vector<double> wall_distance_m_;
};

}  // namespace robot_nav
