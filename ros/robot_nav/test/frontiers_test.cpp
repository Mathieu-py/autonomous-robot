#include "robot_nav/frontiers.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "drawn_grid.hpp"
#include "robot_nav/a_star.hpp"

using robot_nav::AStar;
using robot_nav::Cell;
using robot_nav::CostGrid;
using robot_nav::Frontier;
using robot_nav::GridPlacement;

namespace {

const GridPlacement kPlacement{0.0, 0.0, kResolutionM};

// Walls along the top, bottom and left; free up to column 19, unmapped beyond.
Drawing room_open_to_the_right() {
  Drawing rows = open_drawing(30, 20);
  for (int col = 0; col < 30; ++col) {
    draw(rows, {col, 0}, '#');
    draw(rows, {col, 19}, '#');
  }
  for (int row = 1; row < 19; ++row) {
    draw(rows, {0, row}, '#');
    for (int col = 20; col < 30; ++col) {
      draw(rows, {col, row}, '?');
    }
  }
  return rows;
}

std::vector<Frontier> frontiers_from(const Drawing& rows, Cell robot) {
  const CostGrid grid = grid_from(rows);
  return robot_nav::find_frontiers(occupancy_from(rows), grid, AStar(grid).costs_from(robot),
                                   kPlacement);
}

}  // namespace

TEST(Frontiers, FillsAnUnmappedSpeckInOpenFloor) {
  Drawing rows = open_drawing(9, 9);
  draw(rows, {4, 4}, '?');
  const std::vector<int8_t> filled = robot_nav::with_specks_filled(occupancy_from(rows), 9, 9);
  EXPECT_EQ(filled[4 * 9 + 4], 0);
}

TEST(Frontiers, KeepsTheStraightEdgeOfUnmappedSpace) {
  const Drawing rows = room_open_to_the_right();
  const std::vector<int8_t> occupancy = occupancy_from(rows);
  EXPECT_EQ(robot_nav::with_specks_filled(occupancy, 30, 20), occupancy);
}

TEST(Frontiers, FindsTheEdgeOfUnmappedSpaceAsOneFrontier) {
  const std::vector<Frontier> frontiers = frontiers_from(room_open_to_the_right(), {5, 10});
  ASSERT_EQ(frontiers.size(), 1u);
  EXPECT_EQ(frontiers[0].points.size(), 18u);  // column 19, rows 1 to 18
  for (const auto& point : frontiers[0].points) {
    EXPECT_EQ(kPlacement.cell_at(point).col, 19);
  }
}

TEST(Frontiers, GoesNoNearerThanItMustToSeePast) {
  // Clear of the walls' extra cost.
  const std::vector<Frontier> frontiers = frontiers_from(room_open_to_the_right(), {8, 10});
  ASSERT_EQ(frontiers.size(), 1u);
  ASSERT_TRUE(frontiers[0].goal);
  // Column 9 is 0.5 m from column 19; the robot's row is the cheapest way.
  EXPECT_EQ(kPlacement.cell_at(*frontiers[0].goal), (Cell{9, 10}));
  EXPECT_NEAR(frontiers[0].cost, kResolutionM, 1e-9);
}

TEST(Frontiers, LooksPastPlacesToAvoid) {
  const Drawing rows = room_open_to_the_right();
  const CostGrid grid = grid_from(rows);
  const robot_nav::Point2d tried = kPlacement.centre_of({9, 10});
  const std::vector<Frontier> frontiers =
      robot_nav::find_frontiers(occupancy_from(rows), grid, AStar(grid).costs_from({8, 10}),
                                kPlacement, {tried}, 0.5);
  ASSERT_EQ(frontiers.size(), 1u);
  ASSERT_TRUE(frontiers[0].goal);
  const Cell goal = kPlacement.cell_at(*frontiers[0].goal);
  EXPECT_GE(std::hypot(goal.col - 9, goal.row - 10) * kResolutionM, 0.5);
  EXPECT_TRUE(grid.is_passable(goal));
  EXPECT_GE(goal.col, 9);  // still within 0.5 m of the frontier
}

TEST(Frontiers, IgnoresAFewCellsOfFrontier) {
  Drawing rows = room_open_to_the_right();
  for (int row = 1; row < 19; ++row) {
    if (row < 9 || row > 11) {
      draw(rows, {19, row}, '#');
    }
  }
  EXPECT_TRUE(frontiers_from(rows, {5, 10}).empty());
}

TEST(Frontiers, FindsNoneInAClosedRoom) {
  Drawing rows = room_open_to_the_right();
  for (int row = 1; row < 19; ++row) {
    draw(rows, {19, row}, '#');
  }
  EXPECT_TRUE(frontiers_from(rows, {5, 10}).empty());
}

TEST(Frontiers, GivesNoGoalForOneItCantReach) {
  Drawing rows = room_open_to_the_right();
  for (int row = 1; row < 19; ++row) {
    draw(rows, {10, row}, '#');  // the robot is shut in on the left
  }
  const std::vector<Frontier> frontiers = frontiers_from(rows, {5, 10});
  ASSERT_EQ(frontiers.size(), 1u);
  EXPECT_FALSE(frontiers[0].goal);
}

TEST(Frontiers, MakesWallsWhereTheBumperHit) {
  const GridPlacement placement{-1.0, 2.0, 0.05};
  const std::vector<int8_t> floor(4 * 3, 0);
  const std::vector<int8_t> walled = robot_nav::with_walls_at(
      floor, 4, 3, placement, {placement.centre_of({2, 1}), {5.0, 5.0}});
  std::vector<int8_t> expected = floor;
  expected[1 * 4 + 2] = 100;
  EXPECT_EQ(walled, expected);
}

TEST(Frontiers, PlacesCellsOnTheFloor) {
  const GridPlacement placement{-2.0, 1.0, 0.05};
  const Cell cell{7, 3};
  const robot_nav::Point2d centre = placement.centre_of(cell);
  EXPECT_NEAR(centre.x_m, -2.0 + 7.5 * 0.05, 1e-12);
  EXPECT_NEAR(centre.y_m, 1.0 + 3.5 * 0.05, 1e-12);
  EXPECT_EQ(placement.cell_at(centre), cell);
}
