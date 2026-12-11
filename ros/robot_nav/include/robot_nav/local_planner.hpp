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
#include "robot_nav/velocity_ramp.hpp"

// DWA-style avoidance in base_link (x ahead, y left). Each candidate command is
// driven for a horizon from the current one, within the ramp's limits. Pure
// pursuit's own command goes through while the path ahead is clear and its
// trajectory, as far as its lookahead, where it will have steered again,
// keeps the room the path itself has, up to kRoomM, so with nothing
// in the way nothing changes, but it can't cut a corner nearer than the path
// goes. Otherwise the candidate that gets the robot furthest toward a target
// past the obstacle, measured as the driving distance round the obstacles (by
// straight-line distance, stopping square in front of a box would beat going
// round it), metres within kRoomM of them counting extra, and room up to
// kRoomM scoring better, among those that keep kMarginM less kApproachSlackM,
// so it can slide past what's beside it.
// Already nearer than that, a move may dip the slack nearer, or the robot
// would freeze, but must end no nearer: it can't creep in a little at a time.
// No ROS.
namespace robot_nav {

// Driving distances to a target round the obstacles, on a grid about the
// robot, as Nav2's costmap inflation: a metre nearer an obstacle than room_m
// counts extra, so the quickest way keeps room where it can. Cells nearer
// than keep_clear_m are blocked, except the robot's own: it's there, and
// blocked, no move would seem to get it closer.
class DistanceField {
 public:
  static constexpr double kCellM = 0.025;
  static constexpr int kHalfCells = 64;  // 1.6 m each way
  static constexpr double kWayRingM = 0.1;
  static constexpr int kWaySamples = 24;
  // How many metres extra a metre at keep_clear_m counts, falling to none at
  // room_m.
  static constexpr double kNearExtra = 2.0;

  DistanceField(const std::vector<Point2d>& obstacles, const Point2d& target,
                double keep_clear_m, double room_m)
      : keep_clear_m_(keep_clear_m),
        room_m_(room_m),
        distances_m_(kCells * kCells, kInfinity),
        nearest_m_(kCells * kCells, kInfinity) {
    measure_nearest(obstacles);
    const int target_cell = cell(inside(target));
    if (target_cell >= 0 && !is_blocked(target_cell)) {
      spread_from(target_cell);
    }
  }

  // Infinite off the grid, in a blocked cell or where the target can't be
  // reached.
  double at(const Point2d& p) const {
    const int c = cell(p);
    return c < 0 ? kInfinity : distances_m_[c];
  }

  // What driving through poses, from the origin, counts above its length.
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

  // From p, the direction of the quickest way to the target: toward the
  // lowest point on a ring round it. None if nothing on the ring reaches it.
  std::optional<double> way_rad(const Point2d& p) const {
    double lowest_m = kInfinity;
    std::optional<double> way;
    for (int i = 0; i < kWaySamples; ++i) {
      const double angle_rad = 2.0 * std::numbers::pi * i / kWaySamples;
      const double distance_m = at({p.x_m + kWayRingM * std::cos(angle_rad),
                                    p.y_m + kWayRingM * std::sin(angle_rad)});
      if (distance_m < lowest_m) {
        lowest_m = distance_m;
        way = angle_rad;
      }
    }
    return way;
  }

 private:
  static constexpr int kCells = 2 * kHalfCells;
  static constexpr int kRobotCell = kHalfCells * kCells + kHalfCells;
  static constexpr double kInfinity = std::numeric_limits<double>::infinity();

  // -1 off the grid.
  static int cell(const Point2d& p) {
    const int col = static_cast<int>(std::floor(p.x_m / kCellM)) + kHalfCells;
    const int row = static_cast<int>(std::floor(p.y_m / kCellM)) + kHalfCells;
    return col < 0 || row < 0 || col >= kCells || row >= kCells
               ? -1
               : row * kCells + col;
  }

  // A target off the grid, brought back in along its direction.
  static Point2d inside(const Point2d& p) {
    const double edge_m = (kHalfCells - 1) * kCellM;
    const double furthest_m = std::max(std::abs(p.x_m), std::abs(p.y_m));
    return furthest_m <= edge_m ? p
                                : Point2d{p.x_m * edge_m / furthest_m,
                                          p.y_m * edge_m / furthest_m};
  }

  // Each cell's centre to its nearest obstacle, out to room_m.
  void measure_nearest(const std::vector<Point2d>& obstacles) {
    const int reach = static_cast<int>(std::ceil(room_m_ / kCellM));
    for (const Point2d& o : obstacles) {
      const int col0 =
          static_cast<int>(std::floor(o.x_m / kCellM)) + kHalfCells;
      const int row0 =
          static_cast<int>(std::floor(o.y_m / kCellM)) + kHalfCells;
      for (int row = std::max(0, row0 - reach);
           row <= std::min(kCells - 1, row0 + reach); ++row) {
        for (int col = std::max(0, col0 - reach);
             col <= std::min(kCells - 1, col0 + reach); ++col) {
          const double x = (col - kHalfCells + 0.5) * kCellM;
          const double y = (row - kHalfCells + 0.5) * kCellM;
          double& nearest_m = nearest_m_[row * kCells + col];
          nearest_m = std::min(nearest_m, std::hypot(x - o.x_m, y - o.y_m));
        }
      }
    }
  }

  bool is_blocked(int c) const {
    return nearest_m_[c] < keep_clear_m_ && c != kRobotCell;
  }

  // 1 from room_m out, rising to 1 + kNearExtra at keep_clear_m.
  double nearness_factor(int c) const {
    return 1.0 + kNearExtra * std::clamp((room_m_ - nearest_m_[c]) /
                                             (room_m_ - keep_clear_m_),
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
      const int col = c % kCells;
      const int row = c / kCells;
      for (int dr = -1; dr <= 1; ++dr) {
        for (int dc = -1; dc <= 1; ++dc) {
          const int r = row + dr;
          const int k = col + dc;
          if ((dr == 0 && dc == 0) || r < 0 || k < 0 || r >= kCells ||
              k >= kCells) {
            continue;
          }
          const int next = r * kCells + k;
          const double step_m =
              (dr != 0 && dc != 0 ? std::numbers::sqrt2 : 1.0) * kCellM *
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
  double room_m_;
  std::vector<double> distances_m_;
  std::vector<double> nearest_m_;
};

class LocalPlanner {
 public:
  static constexpr double kMarginM = 0.03;
  // Kept where there's room for it, against the LiDAR's and the pose's errors.
  static constexpr double kRoomM = 0.1;
  // Pure pursuit rides about this far inside the path on gentle bends.
  static constexpr double kOffPathM = 0.01;
  // Going round, lets it slide past what's beside it, whose nearest point is a
  // little ahead; a real approach closes far more over the horizon. The margin
  // less this stays above the safety stop's 1 cm, so going round never trips
  // it.
  static constexpr double kApproachSlackM = 0.005;
  static constexpr double kHorizonS = 2.0;
  static constexpr double kPreferredCheckM = 0.4;  // PathFollower::kLookaheadM
  static constexpr double kStepS = 0.1;
  static constexpr int kSpeedSamples = 5;
  static constexpr int kTurnSamples = 21;
  static constexpr double kProgressWeight = 0.7;
  static constexpr double kHeadingWeight = 0.1;
  static constexpr double kClearanceWeight = 0.2;

  LocalPlanner(double robot_radius_m, double max_turn_radps)
      : robot_radius_m_(robot_radius_m), max_turn_radps_(max_turn_radps) {}

  // preferred: pure pursuit's command while the path ahead is clear, and
  // path_ahead the path it follows. Trajectories stop goal_distance_m along,
  // as the robot stops at the goal. Zero only if no candidate is clear,
  // turning on the spot included.
  Velocity choose(
      const Velocity& current, const std::optional<Velocity>& preferred,
      const std::vector<Point2d>& path_ahead, const Point2d& target,
      const std::vector<Point2d>& obstacles, double max_speed_mps,
      double goal_distance_m = std::numeric_limits<double>::infinity()) const {
    const std::vector<Point2d> near =
        within_reach(obstacles, current, max_speed_mps);
    const double check_m = std::min(goal_distance_m, kPreferredCheckM);
    if (preferred && keeps(trajectory(current, *preferred, check_m), near,
                           room_to_keep_m(path_ahead, obstacles))) {
      return *preferred;
    }
    const DistanceField field(obstacles, target, robot_radius_m_ + kMarginM,
                              robot_radius_m_ + kRoomM);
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
        if (!keeps(poses, near, kMarginM - kApproachSlackM)) {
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
                std::clamp(clearance_m(poses, near) / kRoomM, 0.0, 1.0);
        if (score > best_score) {
          best_score = score;
          best = candidate;
        }
      }
    }
    return best;
  }

  // The least room between the robot's edge, at any of points, and an obstacle.
  double room_m(const std::vector<Point2d>& points,
                const std::vector<Point2d>& obstacles) const {
    double least_m = std::numeric_limits<double>::infinity();
    for (const Point2d& p : points) {
      least_m =
          std::min(least_m, edge_distance_m({p.x_m, p.y_m, 0.0}, obstacles));
    }
    return least_m;
  }

  // The nearest the robot's edge comes to an obstacle while driving command.
  double clearance_m(const Velocity& current, const Velocity& command,
                     const std::vector<Point2d>& obstacles) const {
    return clearance_m(trajectory(current, command), obstacles);
  }

 private:
  // Poses after each step, from the robot at the origin facing +x, going no
  // further once it has driven max_travel_m.
  static std::vector<Pose2d> trajectory(
      const Velocity& current, const Velocity& command,
      double max_travel_m = std::numeric_limits<double>::infinity()) {
    VelocityRamp ramp(current);
    Pose2d pose{0.0, 0.0, 0.0};
    std::vector<Pose2d> poses;
    double travelled_m = 0.0;
    const int steps = static_cast<int>(std::lround(kHorizonS / kStepS));
    for (int i = 0; i < steps; ++i) {
      const Velocity v = ramp.step_toward(command, kStepS);
      const double step_m = std::min(std::abs(v.speed_mps) * kStepS,
                                     std::max(0.0, max_travel_m - travelled_m));
      travelled_m += step_m;
      const double forward_m = std::copysign(step_m, v.speed_mps);
      pose.x_m += forward_m * std::cos(pose.yaw_rad);
      pose.y_m += forward_m * std::sin(pose.yaw_rad);
      pose.yaw_rad += v.turn_radps * kStepS;
      poses.push_back(pose);
    }
    return poses;
  }

  // What pure pursuit must keep: the path's own room, less kOffPathM, up to
  // kRoomM.
  double room_to_keep_m(const std::vector<Point2d>& path_ahead,
                        const std::vector<Point2d>& obstacles) const {
    return std::clamp(room_m(path_ahead, obstacles) - kOffPathM, kMarginM,
                      kRoomM);
  }

  // Keeps clearance_m_to_keep. Already nearer, it may come the slack nearer
  // passing what's beside it, but must end no nearer than it starts.
  bool keeps(const std::vector<Pose2d>& poses,
             const std::vector<Point2d>& obstacles,
             double clearance_m_to_keep) const {
    const double start_m = edge_distance_m({0.0, 0.0, 0.0}, obstacles);
    if (start_m >= clearance_m_to_keep) {
      return clearance_m(poses, obstacles) >= clearance_m_to_keep;
    }
    return clearance_m(poses, obstacles) >= start_m - kApproachSlackM &&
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

  // The driving distance closed, less what getting there counted above its
  // length, as a share of the most the top speed could close over the
  // horizon: -1 if the end can't reach the target, 0 if the robot's own cell
  // can't.
  static double progress(double start_m, double end_m, double max_speed_mps) {
    if (!std::isfinite(start_m) || max_speed_mps <= 0.0) {
      return 0.0;
    }
    if (!std::isfinite(end_m)) {
      return -1.0;
    }
    return (start_m - end_m) / (max_speed_mps * kHorizonS);
  }

  // 1 facing the way round from the trajectory's end, 0 facing away; straight
  // at the target where the field has no way. Hemmed in, this turns the robot
  // toward the way out rather than at a target it can't drive at.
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

  // Only points the horizon could reach count.
  std::vector<Point2d> within_reach(const std::vector<Point2d>& obstacles,
                                    const Velocity& current,
                                    double max_speed_mps) const {
    const double reach_m =
        std::max(std::abs(current.speed_mps), max_speed_mps) * kHorizonS +
        robot_radius_m_ + kRoomM;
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
