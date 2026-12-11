#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <queue>
#include <utility>
#include <vector>

#include "robot_nav/geometry.hpp"
#include "robot_nav/path_follower.hpp"
#include "robot_nav/velocity_ramp.hpp"

// DWA-style avoidance in base_link (x ahead, y left). Pure pursuit's command
// goes through while it keeps enough clearance; otherwise the candidate that
// gets furthest round the obstacles does.
namespace robot_nav {

// Driving distances to a target round the obstacles, on a grid about the robot.
// Cells nearer an obstacle than preferred_clear_m cost extra, and those nearer
// than keep_clear_m are blocked.
class DistanceField {
 public:
  static constexpr double kCellSizeM = 0.025;
  static constexpr int kHalfWidthCells = 64;  // 1.6 m each way
  static constexpr double kWayRingRadiusM = 0.1;
  static constexpr int kWayRingSamples = 24;
  // The extra cost per metre at keep_clear_m, falling to none at
  // preferred_clear_m.
  static constexpr double kMaxNearnessPenalty = 2.0;

  DistanceField(const std::vector<Point2d>& obstacles, const Point2d& target,
                double keep_clear_m, double preferred_clear_m)
      : keep_clear_m_(keep_clear_m),
        preferred_clear_m_(preferred_clear_m),
        distances_m_(kWidthCells * kWidthCells, kInfinity),
        nearest_m_(kWidthCells * kWidthCells, kInfinity) {
    measure_nearest(obstacles);
    const int target_cell = cell(inside(target));
    if (target_cell >= 0 && !is_blocked(target_cell)) {
      spread_from(target_cell);
    }
  }

  // Infinite off the grid or where the target can't be reached.
  double at(const Point2d& p) const {
    const int c = cell(p);
    return c < 0 ? kInfinity : distances_m_[c];
  }

  // What driving through poses costs above its length.
  double extra_m(const std::vector<Pose2d>& poses) const {
    double extra_m = 0.0;
    Pose2d from{0.0, 0.0, 0.0};
    for (const Pose2d& pose : poses) {
      const int c = cell({pose.x_m, pose.y_m});
      const double factor = c < 0 ? 1.0 : nearness_factor(c);
      extra_m +=
          std::hypot(pose.x_m - from.x_m, pose.y_m - from.y_m) * (factor - 1.0);
      from = pose;
    }
    return extra_m;
  }

  // The direction from p of the quickest way to the target, if there is one.
  std::optional<double> way_rad(const Point2d& p) const {
    double lowest_m = kInfinity;
    std::optional<double> way;
    for (int i = 0; i < kWayRingSamples; ++i) {
      const double angle_rad = 2.0 * std::numbers::pi * i / kWayRingSamples;
      const double distance_m =
          at({p.x_m + kWayRingRadiusM * std::cos(angle_rad),
              p.y_m + kWayRingRadiusM * std::sin(angle_rad)});
      if (distance_m < lowest_m) {
        lowest_m = distance_m;
        way = angle_rad;
      }
    }
    return way;
  }

 private:
  static constexpr int kWidthCells = 2 * kHalfWidthCells;
  static constexpr int kRobotCell =
      kHalfWidthCells * kWidthCells + kHalfWidthCells;
  static constexpr double kInfinity = std::numeric_limits<double>::infinity();

  // -1 off the grid.
  static int cell(const Point2d& p) {
    const int col =
        static_cast<int>(std::floor(p.x_m / kCellSizeM)) + kHalfWidthCells;
    const int row =
        static_cast<int>(std::floor(p.y_m / kCellSizeM)) + kHalfWidthCells;
    return col < 0 || row < 0 || col >= kWidthCells || row >= kWidthCells
               ? -1
               : row * kWidthCells + col;
  }

  // A target off the grid, brought back in along its direction.
  static Point2d inside(const Point2d& p) {
    const double edge_m = (kHalfWidthCells - 1) * kCellSizeM;
    const double furthest_m = std::max(std::abs(p.x_m), std::abs(p.y_m));
    return furthest_m <= edge_m ? p
                                : Point2d{p.x_m * edge_m / furthest_m,
                                          p.y_m * edge_m / furthest_m};
  }

  // From each cell's centre, out to preferred_clear_m.
  void measure_nearest(const std::vector<Point2d>& obstacles) {
    const int reach =
        static_cast<int>(std::ceil(preferred_clear_m_ / kCellSizeM));
    for (const Point2d& o : obstacles) {
      const int col0 =
          static_cast<int>(std::floor(o.x_m / kCellSizeM)) + kHalfWidthCells;
      const int row0 =
          static_cast<int>(std::floor(o.y_m / kCellSizeM)) + kHalfWidthCells;
      for (int row = std::max(0, row0 - reach);
           row <= std::min(kWidthCells - 1, row0 + reach); ++row) {
        for (int col = std::max(0, col0 - reach);
             col <= std::min(kWidthCells - 1, col0 + reach); ++col) {
          const double x = (col - kHalfWidthCells + 0.5) * kCellSizeM;
          const double y = (row - kHalfWidthCells + 0.5) * kCellSizeM;
          double& nearest_m = nearest_m_[row * kWidthCells + col];
          nearest_m = std::min(nearest_m, std::hypot(x - o.x_m, y - o.y_m));
        }
      }
    }
  }

  bool is_blocked(int c) const {
    // Never the robot's own cell, or no move would seem to get it closer.
    return nearest_m_[c] < keep_clear_m_ && c != kRobotCell;
  }

  double nearness_factor(int c) const {
    return 1.0 + kMaxNearnessPenalty *
                     std::clamp((preferred_clear_m_ - nearest_m_[c]) /
                                    (preferred_clear_m_ - keep_clear_m_),
                                0.0, 1.0);
  }

  // Dijkstra over the 8 neighbours.
  void spread_from(int target_cell) {
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
    distances_m_[target_cell] = 0.0;
    open.push({0.0, target_cell});
    while (!open.empty()) {
      const auto [distance_m, c] = open.top();
      open.pop();
      if (distance_m > distances_m_[c]) {
        continue;
      }
      const int col = c % kWidthCells;
      const int row = c / kWidthCells;
      for (int dr = -1; dr <= 1; ++dr) {
        for (int dc = -1; dc <= 1; ++dc) {
          const int r = row + dr;
          const int k = col + dc;
          if ((dr == 0 && dc == 0) || r < 0 || k < 0 || r >= kWidthCells ||
              k >= kWidthCells) {
            continue;
          }
          const int next = r * kWidthCells + k;
          const double step_m =
              (dr != 0 && dc != 0 ? std::numbers::sqrt2 : 1.0) * kCellSizeM *
              nearness_factor(next);
          if (!is_blocked(next) && distance_m + step_m < distances_m_[next]) {
            distances_m_[next] = distance_m + step_m;
            open.push({distances_m_[next], next});
          }
        }
      }
    }
  }

  double keep_clear_m_;
  double preferred_clear_m_;
  std::vector<double> distances_m_;
  std::vector<double> nearest_m_;
};

class LocalPlanner {
 public:
  static constexpr double kMinClearanceM = 0.03;
  // Kept where there's space for it.
  static constexpr double kPreferredClearanceM = 0.1;
  // How far inside the path pure pursuit cuts gentle bends.
  static constexpr double kCornerCutAllowanceM = 0.01;
  // Lets it slide past what's beside it. kMinClearanceM less this must stay
  // above kSafetyMarginM, or going round would trip the safety stop.
  static constexpr double kClearanceSlackM = 0.005;
  static constexpr double kHorizonS = 2.0;
  static constexpr double kPreferredCheckDistanceM = PathFollower::kLookaheadM;
  static constexpr double kTrajectoryStepS = 0.1;
  static constexpr int kSpeedSamples = 5;
  static constexpr int kTurnSamples = 21;
  static constexpr double kProgressWeight = 0.7;
  static constexpr double kHeadingWeight = 0.1;
  static constexpr double kClearanceWeight = 0.2;

  LocalPlanner(double robot_radius_m, double max_turn_radps)
      : robot_radius_m_(robot_radius_m), max_turn_radps_(max_turn_radps) {}

  // preferred: pure pursuit's command, while the path ahead is clear. Returns
  // zero only if no candidate is clear, turning on the spot included.
  Velocity choose(
      const Velocity& current, const std::optional<Velocity>& preferred,
      const std::vector<Point2d>& path_ahead, const Point2d& target,
      const std::vector<Point2d>& obstacles, double max_speed_mps,
      double goal_distance_m = std::numeric_limits<double>::infinity()) const {
    const std::vector<Point2d> near =
        within_reach(obstacles, current, max_speed_mps);
    const double check_m = std::min(goal_distance_m, kPreferredCheckDistanceM);
    if (preferred && keeps(trajectory(current, *preferred, check_m), near,
                           clearance_to_keep_m(path_ahead, obstacles))) {
      return *preferred;
    }
    const DistanceField field(obstacles, target,
                              robot_radius_m_ + kMinClearanceM,
                              robot_radius_m_ + kPreferredClearanceM);
    const double start_m = field.at({0.0, 0.0});
    Velocity best{};
    double best_score = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < kSpeedSamples; ++i) {
      for (int j = 0; j < kTurnSamples; ++j) {
        const Velocity candidate{
            max_speed_mps * i / (kSpeedSamples - 1),
            max_turn_radps_ * (2.0 * j / (kTurnSamples - 1) - 1.0)};
        const std::vector<Pose2d> poses =
            trajectory(current, candidate, goal_distance_m);
        if (!keeps(poses, near, kMinClearanceM - kClearanceSlackM)) {
          continue;
        }
        const Pose2d& end = poses.back();
        const double score =
            kProgressWeight *
                progress(start_m,
                         field.at({end.x_m, end.y_m}) + field.extra_m(poses),
                         max_speed_mps) +
            kHeadingWeight * heading_along_the_way(end, field, target) +
            kClearanceWeight *
                std::clamp(clearance_m(poses, near) / kPreferredClearanceM, 0.0,
                           1.0);
        if (score > best_score) {
          best_score = score;
          best = candidate;
        }
      }
    }
    return best;
  }

  // The robot's least clearance at any of points.
  double clearance_m(const std::vector<Point2d>& points,
                     const std::vector<Point2d>& obstacles) const {
    double least_m = std::numeric_limits<double>::infinity();
    for (const Point2d& p : points) {
      least_m =
          std::min(least_m, edge_distance_m({p.x_m, p.y_m, 0.0}, obstacles));
    }
    return least_m;
  }

  // The robot's least clearance while driving command.
  double clearance_m(const Velocity& current, const Velocity& command,
                     const std::vector<Point2d>& obstacles) const {
    return clearance_m(trajectory(current, command), obstacles);
  }

 private:
  // Poses after each step, from the origin facing +x, up to max_travel_m.
  static std::vector<Pose2d> trajectory(
      const Velocity& current, const Velocity& command,
      double max_travel_m = std::numeric_limits<double>::infinity()) {
    VelocityRamp ramp(current);
    Pose2d pose{0.0, 0.0, 0.0};
    std::vector<Pose2d> poses;
    double travelled_m = 0.0;
    const int steps =
        static_cast<int>(std::lround(kHorizonS / kTrajectoryStepS));
    for (int i = 0; i < steps; ++i) {
      const Velocity v = ramp.step_toward(command, kTrajectoryStepS);
      const double step_m = std::min(std::abs(v.speed_mps) * kTrajectoryStepS,
                                     std::max(0.0, max_travel_m - travelled_m));
      travelled_m += step_m;
      const double forward_m = std::copysign(step_m, v.speed_mps);
      pose.x_m += forward_m * std::cos(pose.yaw_rad);
      pose.y_m += forward_m * std::sin(pose.yaw_rad);
      pose.yaw_rad += v.turn_radps * kTrajectoryStepS;
      poses.push_back(pose);
    }
    return poses;
  }

  // Pure pursuit needn't keep more clearance than the path itself has.
  double clearance_to_keep_m(const std::vector<Point2d>& path_ahead,
                             const std::vector<Point2d>& obstacles) const {
    return std::clamp(clearance_m(path_ahead, obstacles) - kCornerCutAllowanceM,
                      kMinClearanceM, kPreferredClearanceM);
  }

  // Already nearer than clearance_m_to_keep, it must end no nearer than it
  // starts.
  bool keeps(const std::vector<Pose2d>& poses,
             const std::vector<Point2d>& obstacles,
             double clearance_m_to_keep) const {
    const double start_m = edge_distance_m({0.0, 0.0, 0.0}, obstacles);
    if (start_m >= clearance_m_to_keep) {
      return clearance_m(poses, obstacles) >= clearance_m_to_keep;
    }
    return clearance_m(poses, obstacles) >= start_m - kClearanceSlackM &&
           edge_distance_m(poses.back(), obstacles) >= start_m - 1e-9;
  }

  double clearance_m(const std::vector<Pose2d>& poses,
                     const std::vector<Point2d>& obstacles) const {
    double nearest_m = std::numeric_limits<double>::infinity();
    for (const Pose2d& pose : poses) {
      nearest_m = std::min(nearest_m, edge_distance_m(pose, obstacles));
    }
    return nearest_m;
  }

  double edge_distance_m(const Pose2d& pose,
                         const std::vector<Point2d>& obstacles) const {
    double nearest_m = std::numeric_limits<double>::infinity();
    for (const Point2d& p : obstacles) {
      nearest_m =
          std::min(nearest_m, std::hypot(p.x_m - pose.x_m, p.y_m - pose.y_m));
    }
    return nearest_m - robot_radius_m_;
  }

  // The share of the top speed's distance closed: -1 if the end can't reach the
  // target, 0 if the start can't.
  static double progress(double start_m, double end_m, double max_speed_mps) {
    if (!std::isfinite(start_m) || max_speed_mps <= 0.0) {
      return 0.0;
    }
    if (!std::isfinite(end_m)) {
      return -1.0;
    }
    return (start_m - end_m) / (max_speed_mps * kHorizonS);
  }

  // 1 facing the way round, 0 facing away.
  static double heading_along_the_way(const Pose2d& end,
                                      const DistanceField& field,
                                      const Point2d& target) {
    const std::optional<double> way = field.way_rad({end.x_m, end.y_m});
    const double bearing_rad =
        way ? *way : std::atan2(target.y_m - end.y_m, target.x_m - end.x_m);
    return 1.0 - std::abs(std::remainder(bearing_rad - end.yaw_rad,
                                         2.0 * std::numbers::pi)) /
                     std::numbers::pi;
  }

  std::vector<Point2d> within_reach(const std::vector<Point2d>& obstacles,
                                    const Velocity& current,
                                    double max_speed_mps) const {
    const double reach_m =
        std::max(std::abs(current.speed_mps), max_speed_mps) * kHorizonS +
        robot_radius_m_ + kPreferredClearanceM;
    std::vector<Point2d> near;
    for (const Point2d& p : obstacles) {
      if (std::hypot(p.x_m, p.y_m) <= reach_m) {
        near.push_back(p);
      }
    }
    return near;
  }

  double robot_radius_m_;
  double max_turn_radps_;
};

}  // namespace robot_nav
