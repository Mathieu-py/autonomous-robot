#include "robot_nav/cost_grid.hpp"

#include <gtest/gtest.h>

#include "drawn_grid.hpp"

using robot_nav::CostGrid;

TEST(CostGrid, BlocksCellsWithinTheRobotsRadiusOfAWall) {
  Drawing rows = open_drawing(11, 11);
  draw(rows, {5, 5}, '#');
  const CostGrid grid = grid_from(rows);
  EXPECT_FALSE(grid.is_passable({5, 5}));
  EXPECT_FALSE(grid.is_passable({7, 5}));  // 0.10 m away
  EXPECT_FALSE(grid.is_passable({7, 6}));  // 0.11 m
  EXPECT_TRUE(grid.is_passable({7, 7}));   // 0.14 m
  EXPECT_TRUE(grid.is_passable({8, 5}));   // 0.15 m
}

TEST(CostGrid, TreatsUnmappedCellsAsWalls) {
  Drawing rows = open_drawing(11, 11);
  draw(rows, {5, 5}, '?');
  const CostGrid grid = grid_from(rows);
  EXPECT_FALSE(grid.is_passable({7, 5}));
  EXPECT_TRUE(grid.is_passable({8, 5}));
}

TEST(CostGrid, CostsMoreNearerAWall) {
  Drawing rows = open_drawing(12, 3);
  for (int row = 0; row < 3; ++row) {
    draw(rows, {0, row}, '#');
  }
  const CostGrid grid = grid_from(rows);
  EXPECT_GT(grid.cost_per_m({3, 1}), grid.cost_per_m({5, 1}));  // 0.15, 0.25 m
  EXPECT_LT(grid.cost_per_m({3, 1}), 1.0 + CostGrid::kMaxWallPenalty);
  EXPECT_GT(grid.cost_per_m({5, 1}), 1.0);
  EXPECT_DOUBLE_EQ(grid.cost_per_m({8, 1}), 1.0);  // 0.40 m: open space
}

TEST(CostGrid, ContainsOnlyCellsOnTheMap) {
  const CostGrid grid = grid_from(open_drawing(4, 3));
  EXPECT_TRUE(grid.contains({0, 0}));
  EXPECT_TRUE(grid.contains({3, 2}));
  EXPECT_FALSE(grid.contains({4, 0}));
  EXPECT_FALSE(grid.contains({0, 3}));
  EXPECT_FALSE(grid.contains({-1, 0}));
}
