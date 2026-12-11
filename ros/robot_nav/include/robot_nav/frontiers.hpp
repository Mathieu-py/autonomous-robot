#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <optional>
#include <vector>

#include "robot_nav/cost_grid.hpp"
#include "robot_nav/geometry.hpp"

// Frontiers: clusters of mapped floor cells that meet unmapped space.
namespace robot_nav {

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

struct Frontier {
  std::vector<Point2d> points;  // its cells' centres
  // Where to see past it from; none if the robot can't get there or drive on
  // through.
  std::optional<Point2d> goal;
  double cost = std::numeric_limits<double>::infinity();  // A*'s, to the goal
};

// Smaller clusters are mostly the ragged edges of walls.
inline constexpr int kMinFrontierCells = 6;
// How near the robot must get to see past a frontier.
inline constexpr double kFrontierViewDistanceM = 0.5;
// An unmapped cell with this many free neighbours is a speck the LiDAR's rays
// missed, and counts as free.
inline constexpr int kSpeckMinFreeNeighbours = 5;

// As nav_msgs/OccupancyGrid's data.
inline bool is_unmapped(int8_t occupancy) { return occupancy < 0; }
inline bool is_free(int8_t occupancy) {
  return occupancy >= 0 && occupancy < CostGrid::kWallOccupancyPercent;
}

inline std::vector<int8_t> with_specks_filled(
    const std::vector<int8_t>& occupancy, int width, int height) {
  std::vector<int8_t> filled = occupancy;
  for (int row = 0; row < height; ++row) {
    for (int col = 0; col < width; ++col) {
      if (!is_unmapped(occupancy[row * width + col])) {
        continue;
      }
      int free_neighbours = 0;
      for (int d_row = -1; d_row <= 1; ++d_row) {
        for (int d_col = -1; d_col <= 1; ++d_col) {
          const int r = row + d_row;
          const int c = col + d_col;
          if ((d_row != 0 || d_col != 0) && r >= 0 && r < height && c >= 0 &&
              c < width && is_free(occupancy[r * width + c])) {
            ++free_neighbours;
          }
        }
      }
      if (free_neighbours >= kSpeckMinFreeNeighbours) {
        filled[row * width + col] = 0;
      }
    }
  }
  return filled;
}

// Walls where the bumper hit something the LiDAR can't see.
inline std::vector<int8_t> with_walls_at(const std::vector<int8_t>& occupancy,
                                         int width, int height,
                                         const GridPlacement& placement,
                                         const std::vector<Point2d>& points) {
  std::vector<int8_t> walled = occupancy;
  for (const Point2d& point : points) {
    const Cell cell = placement.cell_at(point);
    if (cell.col >= 0 && cell.col < width && cell.row >= 0 &&
        cell.row < height) {
      walled[cell.row * width + cell.col] = 100;
    }
  }
  return walled;
}

inline std::vector<int8_t> with_unmapped_as_floor(
    const std::vector<int8_t>& occupancy) {
  std::vector<int8_t> floor = occupancy;
  std::ranges::replace_if(floor, is_unmapped, int8_t{0});
  return floor;
}

namespace detail {

// A free cell beside an unmapped one, or the map's edge.
inline bool is_frontier(const std::vector<int8_t>& occupancy,
                        const CostGrid& grid, Cell cell) {
  if (!is_free(occupancy[grid.index(cell)])) {
    return false;
  }
  for (const Cell step : kStraightNeighbourSteps) {
    const Cell next{cell.col + step.col, cell.row + step.row};
    if (!grid.contains(next) || is_unmapped(occupancy[grid.index(next)])) {
      return true;
    }
  }
  return false;
}

// The frontier cells 8-connected to seed, marking each as clustered.
inline std::vector<Cell> cluster_from(const std::vector<int8_t>& occupancy,
                                      const CostGrid& grid, Cell seed,
                                      std::vector<bool>& is_clustered) {
  std::vector<Cell> cluster{seed};
  is_clustered[grid.index(seed)] = true;
  for (size_t i = 0; i < cluster.size(); ++i) {
    for (const Cell step : kNeighbourSteps) {
      const Cell next{cluster[i].col + step.col, cluster[i].row + step.row};
      if (grid.contains(next) && !is_clustered[grid.index(next)] &&
          is_frontier(occupancy, grid, next)) {
        is_clustered[grid.index(next)] = true;
        cluster.push_back(next);
      }
    }
  }
  return cluster;
}

// Whether the robot could drive straight from one cell to the other.
inline bool can_drive(const CostGrid& grid, Cell from, Cell to) {
  const int steps =
      std::max(std::abs(to.col - from.col), std::abs(to.row - from.row));
  for (int i = 1; i <= steps; ++i) {
    const double share = static_cast<double>(i) / steps;
    const Cell cell{
        from.col + static_cast<int>(std::lround(share * (to.col - from.col))),
        from.row + static_cast<int>(std::lround(share * (to.row - from.row)))};
    if (!grid.is_passable(cell)) {
      return false;
    }
  }
  return true;
}

inline bool is_near_any(const Point2d& point,
                        const std::vector<Point2d>& places, double distance_m) {
  for (const Point2d& place : places) {
    if (std::hypot(point.x_m - place.x_m, point.y_m - place.y_m) < distance_m) {
      return true;
    }
  }
  return false;
}

}  // namespace detail

// Each frontier's goal is the cheapest cell within kFrontierViewDistanceM that
// the robot could drive straight into it from, and none within avoid_m of the
// avoid points. occupancy must have its specks filled.
inline std::vector<Frontier> find_frontiers(
    const std::vector<int8_t>& occupancy, const CostGrid& grid,
    const CostGrid& grid_if_floor, const std::vector<double>& costs,
    const GridPlacement& placement, const std::vector<Point2d>& avoid = {},
    double avoid_m = 0.0) {
  std::vector<Frontier> frontiers;
  std::vector<bool> is_clustered(occupancy.size(), false);
  const int reach = static_cast<int>(
      std::floor(kFrontierViewDistanceM / grid.resolution_m()));
  for (int i = 0; i < grid.width() * grid.height(); ++i) {
    const Cell seed = grid.cell(i);
    if (is_clustered[i] || !detail::is_frontier(occupancy, grid, seed)) {
      continue;
    }
    const std::vector<Cell> cluster =
        detail::cluster_from(occupancy, grid, seed, is_clustered);
    if (cluster.size() < kMinFrontierCells) {
      continue;
    }
    Frontier frontier;
    std::optional<Cell> goal;
    for (const Cell cell : cluster) {
      frontier.points.push_back(placement.centre_of(cell));
      for (int d_row = -reach; d_row <= reach; ++d_row) {
        for (int d_col = -reach; d_col <= reach; ++d_col) {
          const Cell near{cell.col + d_col, cell.row + d_row};
          if (!grid.contains(near) ||
              std::hypot(d_col, d_row) * grid.resolution_m() >
                  kFrontierViewDistanceM) {
            continue;
          }
          if (grid.is_passable(near) &&
              costs[grid.index(near)] < frontier.cost &&
              !detail::is_near_any(placement.centre_of(near), avoid, avoid_m) &&
              detail::can_drive(grid_if_floor, near, cell)) {
            frontier.cost = costs[grid.index(near)];
            goal = near;
          }
        }
      }
    }
    if (goal) {
      frontier.goal = placement.centre_of(*goal);
    }
    frontiers.push_back(std::move(frontier));
  }
  return frontiers;
}

}  // namespace robot_nav
