// Verifies the TOPP-RA solver against problems whose fastest timing is
// known in closed form: bang-bang under an acceleration limit, the
// trapezoid a speed limit adds, the lopsided switch point a constant
// "gravity" term causes - and that it says where a path can't be followed.
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "robotarm/time_optimal.hpp"

using robotarm::PathConstraints;
using robotarm::PathState;
using robotarm::PathTiming;
using robotarm::sample;
using robotarm::time_optimal_timing;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

std::vector<double> unit_grid(int segments) {
  std::vector<double> grid;
  for (int k = 0; k <= segments; k++) {
    grid.push_back(static_cast<double>(k) / segments);
  }
  return grid;
}

// |sddot + bias| <= accel, and sdot <= max_speed if given.
PathConstraints limits(double accel, double bias = 0.0, double max_speed = kInf) {
  PathConstraints rows;
  rows.a = Eigen::Vector2d(1.0, 0.0);
  rows.b = Eigen::Vector2d(0.0, 1.0);
  rows.c = Eigen::Vector2d(bias, 0.0);
  rows.lower = Eigen::Vector2d(-accel, -kInf);
  rows.upper = Eigen::Vector2d(accel, max_speed * max_speed);
  return rows;
}

} // namespace

TEST(TimeOptimal, AccelerationLimitGivesBangBang) {
  // From rest to rest over 1 with |sddot| <= 1: full acceleration to
  // half-way, full braking after - 1 s each, 2 s in all, peak speed 1.
  const std::vector<double> grid = unit_grid(100);
  const PathTiming timing = time_optimal_timing(grid, std::vector<PathConstraints>(grid.size(), limits(1.0)));
  ASSERT_TRUE(timing.ok);
  EXPECT_NEAR(timing.duration(), 2.0, 1e-9);
  EXPECT_NEAR(sample(timing, 1.0).ds, 1.0, 1e-9);
  EXPECT_NEAR(sample(timing, 0.5).dds, 1.0, 1e-9);
  EXPECT_NEAR(sample(timing, 1.5).dds, -1.0, 1e-9);
}

TEST(TimeOptimal, SpeedLimitAddsACruise) {
  // Capped at sdot 0.5: 0.5 s speeding up (0.125 covered), the same
  // slowing down, and 0.75 cruising at 0.5 in between - 2.5 s.
  const std::vector<double> grid = unit_grid(200);
  const PathTiming timing = time_optimal_timing(grid, std::vector<PathConstraints>(grid.size(), limits(1.0, 0.0, 0.5)));
  ASSERT_TRUE(timing.ok);
  EXPECT_NEAR(timing.duration(), 2.5, 1e-2);
  EXPECT_NEAR(sample(timing, 1.25).ds, 0.5, 1e-9);
}

TEST(TimeOptimal, ABiasMakesOneDirectionHarder) {
  // |sddot + 0.5| <= 1: it can only speed up at 0.5 but brake at 1.5, so
  // it accelerates three quarters of the way (0.5 * 0.75 = 1.5 * 0.25)
  // and brakes hard at the end - sqrt(3) + sqrt(3)/3 s.
  const std::vector<double> grid = unit_grid(100);
  const PathTiming timing = time_optimal_timing(grid, std::vector<PathConstraints>(grid.size(), limits(1.0, 0.5)));
  ASSERT_TRUE(timing.ok);
  EXPECT_NEAR(timing.duration(), std::sqrt(3.0) * 4.0 / 3.0, 1e-9);
  EXPECT_NEAR(sample(timing, 1.0).dds, 0.5, 1e-9);
  EXPECT_NEAR(sample(timing, 2.0).dds, -1.5, 1e-9);
}

TEST(TimeOptimal, EverySampleKeepsItsLimits) {
  // Limits that change along the path: the timing must meet each one
  // where it applies, and travel the whole path, start and end at rest.
  const std::vector<double> grid = unit_grid(100);
  std::vector<PathConstraints> constraints;
  for (const double s : grid) {
    constraints.push_back(limits(1.0 + 2.0 * s, 0.3 * std::sin(6.0 * s), 0.4 + 0.5 * s));
  }
  const PathTiming timing = time_optimal_timing(grid, constraints);
  ASSERT_TRUE(timing.ok);

  double last_s = 0.0;
  for (int i = 0; i <= 1000; i++) {
    const PathState state = sample(timing, timing.duration() * i / 1000.0);
    const double accel = 1.0 + 2.0 * state.s;
    const double bias = 0.3 * std::sin(6.0 * state.s);
    // Between grid points the limits move a little under a constant
    // sddot - a small slack, shrinking with the grid.
    EXPECT_LE(std::abs(state.dds + bias), accel + 0.02);
    EXPECT_LE(state.ds, 0.4 + 0.5 * state.s + 1e-2);
    EXPECT_GE(state.s, last_s);
    last_s = state.s;
  }
  EXPECT_DOUBLE_EQ(sample(timing, 0.0).ds, 0.0);
  EXPECT_DOUBLE_EQ(sample(timing, timing.duration()).s, 1.0);
  EXPECT_DOUBLE_EQ(sample(timing, timing.duration()).ds, 0.0);
  EXPECT_DOUBLE_EQ(sample(timing, -1.0).s, 0.0);
}

TEST(TimeOptimal, CrossesAStretchItCouldntStopInAtSpeed) {
  // Past s = 0.6 the bias alone breaks the limit at rest (|0 + 2| > 1) -
  // but braking at 1..3 while moving meets it, and 0.6 of speeding up
  // at 1 is enough speed to brake through the last 0.4.
  const std::vector<double> grid = unit_grid(100);
  std::vector<PathConstraints> constraints;
  for (const double s : grid) {
    constraints.push_back(limits(1.0, s > 0.6 ? 2.0 : 0.0));
  }
  const PathTiming timing = time_optimal_timing(grid, constraints);
  ASSERT_TRUE(timing.ok);
  EXPECT_LE(sample(timing, timing.duration() - 0.1).dds, -1.0 + 1e-9);
}

TEST(TimeOptimal, SaysWhenAPathCantBeFollowed) {
  // The same stretch, harder, with a speed cap too low to carry through
  // it: from the end, braking at >= 2 needs more speed than the cap allows
  // a little way back - nothing gets past there.
  const std::vector<double> grid = unit_grid(100);
  std::vector<PathConstraints> constraints;
  for (const double s : grid) {
    constraints.push_back(limits(1.0, s > 0.6 ? 3.0 : 0.0, 0.3));
  }
  const PathTiming timing = time_optimal_timing(grid, constraints);
  EXPECT_FALSE(timing.ok);
  EXPECT_GE(grid[timing.stuck_at], 0.6);
}

TEST(TimeOptimal, ASpeedOverrideStretchesTheSameMotion) {
  // At half speed: twice as long, through the same s at the same
  // fraction of the way, half the sdot, a quarter of the sddot.
  const std::vector<double> grid = unit_grid(100);
  const PathTiming timing = time_optimal_timing(grid, std::vector<PathConstraints>(grid.size(), limits(1.0)));
  const PathTiming half = robotarm::slowed(timing, 0.5);
  EXPECT_NEAR(half.duration(), 2.0 * timing.duration(), 1e-12);
  for (const double fraction : {0.1, 0.4, 0.7}) {
    const PathState fast = sample(timing, fraction * timing.duration());
    const PathState slow = sample(half, fraction * half.duration());
    EXPECT_NEAR(slow.s, fast.s, 1e-12);
    EXPECT_NEAR(slow.ds, 0.5 * fast.ds, 1e-12);
    EXPECT_NEAR(slow.dds, 0.25 * fast.dds, 1e-12);
  }
}

TEST(TimeOptimal, SmoothingRampsEverySwitch) {
  // The bang-bang move above (|sddot| <= 1, 2 s) averaged over 0.5 s:
  // 0.5 s longer, at rest at the same ends, within the same bounds, and
  // the flip from +1 to -1 at half-way now a ramp - jerk at most 2 / 0.5.
  const std::vector<double> grid = unit_grid(100);
  const PathTiming fast = time_optimal_timing(grid, std::vector<PathConstraints>(grid.size(), limits(1.0)));
  const PathTiming smooth = robotarm::smoothed(fast, 0.5);
  ASSERT_TRUE(smooth.ok);
  EXPECT_NEAR(smooth.duration(), 2.5, 1e-9);
  EXPECT_DOUBLE_EQ(smooth.s.front(), 0.0);
  EXPECT_DOUBLE_EQ(smooth.s.back(), 1.0);
  EXPECT_EQ(smooth.x.front(), 0.0);
  EXPECT_EQ(smooth.x.back(), 0.0);
  double jerk = 0.0;
  for (size_t k = 0; k < smooth.u.size(); k++) {
    EXPECT_LE(std::abs(smooth.u[k]), 1.0 + 1e-6);
    EXPECT_LE(std::sqrt(smooth.x[k]), 1.0 + 1e-6);
    EXPECT_LT(smooth.s[k], smooth.s[k + 1]);
    if (k > 0) {
      jerk = std::max(jerk, std::abs(smooth.u[k] - smooth.u[k - 1]) / (smooth.times[k] - smooth.times[k - 1]));
    }
  }
  EXPECT_LE(jerk, 4.0 * 1.01);
  EXPECT_GT(jerk, 3.5); // the flip does take the whole budget
  // In the middle of the flip, half-way through it: sddot 0, at the
  // middle of the path (the move is symmetric).
  EXPECT_NEAR(sample(smooth, 1.25).dds, 0.0, 0.01);
  EXPECT_NEAR(sample(smooth, 1.25).s, 0.5, 1e-3);
}

TEST(TimeOptimal, SmoothingNothingChangesNothing) {
  const std::vector<double> grid = unit_grid(50);
  const PathTiming fast = time_optimal_timing(grid, std::vector<PathConstraints>(grid.size(), limits(1.0)));
  const PathTiming same = robotarm::smoothed(fast, 0.0);
  EXPECT_EQ(same.times, fast.times);
  EXPECT_EQ(same.u, fast.u);
}
