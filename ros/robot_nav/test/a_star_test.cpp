#include "robot_nav/a_star.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <ostream>
#include <vector>

#include "drawn_grid.hpp"

using robot_nav::AStar;
using robot_nav::Cell;
using robot_nav::CostGrid;

namespace robot_nav {
void PrintTo(const Cell& cell, std::ostream* out) {
  *out << "(" << cell.col << ", " << cell.row << ")";
}
}  // namespace robot_nav

namespace {

using Path = std::vector<Cell>;

// Each cell passable and a neighbour of the one before.
bool is_drivable(const CostGrid& grid, const Path& path) {
  for (size_t i = 0; i < path.size(); ++i) {
    if (!grid.is_passable(path[i])) {
      return false;
    }
    if (i > 0 && (std::abs(path[i].col - path[i - 1].col) > 1 ||
                  std::abs(path[i].row - path[i - 1].row) > 1)) {
      return false;
    }
  }
  return true;
}

int row_where_crossing(const Path& path, int col) {
  for (const Cell cell : path) {
    if (cell.col == col) {
      return cell.row;
    }
  }
  return -1;
}

// What A* pays along a path, as it counts it.
double cost_along(const CostGrid& grid, const Path& path) {
  double cost = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    cost += std::hypot(path[i].col - path[i - 1].col,
                       path[i].row - path[i - 1].row) *
            grid.resolution_m() * grid.cost_per_m(path[i]);
  }
  return cost;
}

// A full-height wall down the middle column, open on gap_rows rows.
Drawing wall_with_gap(int gap_rows) {
  Drawing rows = open_drawing(21, 21);
  const int gap_bottom = (21 - gap_rows) / 2;
  for (int row = 0; row < 21; ++row) {
    if (row < gap_bottom || row >= gap_bottom + gap_rows) {
      draw(rows, {10, row}, '#');
    }
  }
  return rows;
}

}  // namespace

TEST(AStar, DrivesStraightAcrossOpenSpace) {
  const CostGrid grid = grid_from(open_drawing(12, 5));
  const Path path = AStar(grid).plan({1, 2}, {10, 2});
  ASSERT_EQ(path.size(), 10u);
  EXPECT_EQ(path.front(), (Cell{1, 2}));
  EXPECT_EQ(path.back(), (Cell{10, 2}));
  for (const Cell cell : path) {
    EXPECT_EQ(cell.row, 2);
  }
}

TEST(AStar, GoesRoundAWallClearOfItsEnd) {
  Drawing rows = open_drawing(30, 15);
  for (int row = 0; row < 10; ++row) {
    draw(rows, {15, row}, '#');
  }
  const CostGrid grid = grid_from(rows);
  const Path path = AStar(grid).plan({5, 2}, {25, 2});
  ASSERT_FALSE(path.empty());
  EXPECT_TRUE(is_drivable(grid, path));
  EXPECT_GE(row_where_crossing(path, 15), 12);  // 0.15 m past the wall's end
}

TEST(AStar, DrivesOutFromWithinTheRobotsRadiusOfAWall) {
  Drawing rows = open_drawing(30, 15);
  for (int col = 0; col < 30; ++col) {
    draw(rows, {col, 0}, '#');
  }
  const CostGrid grid = grid_from(rows);
  ASSERT_FALSE(grid.is_passable({5, 2}));  // 0.10 m from the wall
  const Path path = AStar(grid).plan({5, 2}, {25, 10});
  ASSERT_FALSE(path.empty());
  EXPECT_EQ(path.front(), (Cell{5, 2}));
  EXPECT_TRUE(is_drivable(grid, Path(path.begin() + 1, path.end())));
}

TEST(AStar, ClimbsOutFromDeepWithinTheRobotsRadiusOfAWall) {
  Drawing rows = open_drawing(30, 15);
  for (int col = 0; col < 30; ++col) {
    draw(rows, {col, 0}, '#');
  }
  const CostGrid grid = grid_from(rows);
  ASSERT_FALSE(grid.is_passable({5, 1}));  // 0.05 m from the wall
  ASSERT_FALSE(grid.is_passable({5, 2}));  // and its neighbour too
  const Path path = AStar(grid).plan({5, 1}, {25, 10});
  ASSERT_FALSE(path.empty());
  EXPECT_EQ(path.front(), (Cell{5, 1}));
  // Out through ever further cells, then only passable ones.
  size_t i = 1;
  while (!grid.is_passable(path[i])) {
    EXPECT_GT(grid.wall_distance_m(path[i]), grid.wall_distance_m(path[i - 1]));
    ++i;
  }
  EXPECT_TRUE(is_drivable(grid, Path(path.begin() + i, path.end())));
}

TEST(AStar, RefusesAGapNarrowerThanTheRobot) {
  const CostGrid grid = grid_from(wall_with_gap(4));  // 0.20 m
  EXPECT_TRUE(AStar(grid).plan({3, 10}, {17, 10}).empty());
}

TEST(AStar, DrivesThroughAGapWiderThanTheRobot) {
  const CostGrid grid = grid_from(wall_with_gap(6));  // 0.30 m, rows 7-12
  const Path path = AStar(grid).plan({3, 10}, {17, 10});
  ASSERT_FALSE(path.empty());
  EXPECT_TRUE(is_drivable(grid, path));
  const int crossing_row = row_where_crossing(path, 10);
  EXPECT_GE(crossing_row, 7);
  EXPECT_LE(crossing_row, 12);
}

TEST(AStar, FindsNoPathIntoAClosedRoom) {
  Drawing rows = open_drawing(25, 15);
  for (int i = 0; i <= 10; ++i) {
    draw(rows, {12 + i, 2}, '#');
    draw(rows, {12 + i, 12}, '#');
    draw(rows, {12, 2 + i}, '#');
    draw(rows, {22, 2 + i}, '#');
  }
  const CostGrid grid = grid_from(rows);
  ASSERT_TRUE(grid.is_passable({17, 7}));
  EXPECT_TRUE(AStar(grid).plan({4, 7}, {17, 7}).empty());
}

TEST(AStar, FindsNoPathToAGoalInsideAWall) {
  Drawing rows = open_drawing(15, 9);
  draw(rows, {11, 4}, '#');
  EXPECT_TRUE(AStar(grid_from(rows)).plan({2, 4}, {11, 4}).empty());
}

TEST(AStar, NeverCutsTheCornerOfAnImpassableCell) {
  Drawing rows = open_drawing(5, 5);
  draw(rows, {1, 2}, '#');
  // A robot small enough that only the wall itself is impassable.
  const CostGrid grid = grid_from(rows, 0.01, 0.02);
  EXPECT_EQ(AStar(grid).plan({1, 1}, {2, 2}), (Path{{1, 1}, {2, 1}, {2, 2}}));
}

TEST(AStar, KeepsToTheMiddleOfACorridor) {
  Drawing rows = open_drawing(40, 11);
  for (int col = 0; col < 40; ++col) {
    draw(rows, {col, 0}, '#');
    draw(rows, {col, 10}, '#');
  }
  const CostGrid grid = grid_from(rows);
  // Start and goal 0.15 m from the lower wall; the middle row is 0.25 m.
  const Path path = AStar(grid).plan({2, 3}, {37, 3});
  ASSERT_FALSE(path.empty());
  EXPECT_EQ(row_where_crossing(path, 20), 5);
}

TEST(AStar, CostsFromTheStartWhatItsPathsCost) {
  const CostGrid grid = grid_from(wall_with_gap(6));
  const std::vector<double> costs = AStar(grid).costs_from({3, 10});
  for (const Cell goal : {Cell{17, 10}, Cell{17, 3}, Cell{5, 16}}) {
    const Path path = AStar(grid).plan({3, 10}, goal);
    ASSERT_FALSE(path.empty());
    EXPECT_NEAR(costs[grid.index(goal)], cost_along(grid, path), 1e-9);
  }
  EXPECT_EQ(costs[grid.index({3, 10})], 0.0);
}

TEST(AStar, CostsNothingItCantReach) {
  const CostGrid grid = grid_from(wall_with_gap(4));  // too narrow
  const std::vector<double> costs = AStar(grid).costs_from({3, 10});
  EXPECT_TRUE(std::isinf(costs[grid.index({17, 10})]));
  EXPECT_TRUE(std::isinf(costs[grid.index({10, 0})]));  // the wall
  EXPECT_TRUE(std::isfinite(costs[grid.index({7, 10})]));
}

TEST(AStar, CostsFromAStartWithinTheRobotsRadiusOfAWall) {
  Drawing rows = open_drawing(30, 15);
  for (int col = 0; col < 30; ++col) {
    draw(rows, {col, 0}, '#');
  }
  const CostGrid grid = grid_from(rows);
  ASSERT_FALSE(grid.is_passable({5, 1}));
  const std::vector<double> costs = AStar(grid).costs_from({5, 1});
  EXPECT_TRUE(std::isfinite(costs[grid.index({25, 10})]));
  EXPECT_TRUE(std::isinf(costs[grid.index({25, 1})]));  // can't climb back in
}
