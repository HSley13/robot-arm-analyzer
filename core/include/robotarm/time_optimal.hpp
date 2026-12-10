#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Dense>

namespace robotarm {

// Time-optimal path parameterization (TOPP): given a geometric path - the
// poses a move passes through, in order, as a function of a path
// coordinate s - find the fastest way to travel it, s(t), that never
// breaks a constraint.
//
// The trick that makes this tractable: along a fixed path q(s), a joint's
// velocity is q'(s)*sdot and its acceleration q'(s)*sddot + q''(s)*sdot^2,
// so any quantity built linearly from accelerations and quadratically from
// velocities - joint speeds and accelerations, and the torques inverse
// dynamics gives (M(q)*qddot + velocity products + gravity) - is, at each
// s, of the form
//
//   a(s)*sddot + b(s)*sdot^2 + c(s).
//
// With x = sdot^2 as the state and u = sddot as the control (dx/ds = 2u),
// every constraint becomes LINEAR in (u, x) at each point of the path.
//
// This solves it the TOPP-RA way (Pham & Pham, "A New Approach to
// Time-Optimal Path Parameterization based on Reachability Analysis",
// IEEE T-RO 2018): on a grid s_0 < ... < s_N, with u constant across each
// segment,
//
//   1. backward pass: from "at rest at the end" (x_N = 0), the set of
//      x_k from which the end can still be reached without breaking
//      anything (the "controllable set" - an interval, found by two tiny
//      linear programs in (u, x) per grid point);
//   2. forward pass: from rest at the start, greedily take the largest u
//      that keeps the next x inside its controllable set - accelerate as
//      hard as allowed, brake only as late as possible, which is what
//      makes it time-optimal.
//
// Unlike integrating forward/backward to find switch points (the classic
// Bobrow / Shin-McKay method), this never fails on the singular points
// numerical integration gets stuck on, and it reports cleanly when a path
// can't be followed at all - e.g. a pose along it is overloaded even
// standing still.
//
// Each segment's u is checked at both of its ends ("collocation"), so the
// constraints hold at every grid point with the acceleration actually used
// next to it - not just with the one used on the way in.

// One grid point's constraints, one row each:
//   lower(j) <= a(j)*sddot + b(j)*sdot^2 + c(j) <= upper(j).
// Use +-infinity for a side that doesn't apply.
struct PathConstraints {
  Eigen::VectorXd a, b, c, lower, upper;
};

// A path's fastest timing: piecewise-constant sddot, at rest at both ends.
struct PathTiming {
  bool ok = false;
  // When !ok: the grid point where it broke down - no way past it exists
  // (or, at 0, no way to start from rest).
  size_t stuck_at = 0;
  std::vector<double> s;     // the grid
  std::vector<double> x;     // sdot^2 at each grid point
  std::vector<double> u;     // sddot across each segment (one fewer)
  std::vector<double> times; // when each grid point is reached, from 0

  double duration() const { return times.empty() ? 0.0 : times.back(); }
};

// `grid` strictly increasing, one PathConstraints per grid point.
PathTiming time_optimal_timing(const std::vector<double> &grid, const std::vector<PathConstraints> &constraints);

// Where along the path a timing is at time t (seconds from its start), and
// how fast: s, sdot, sddot. Before 0 and after duration(): at rest at
// the matching end.
struct PathState {
  double s = 0.0;
  double ds = 0.0;
  double dds = 0.0;
};
PathState sample(const PathTiming &timing, double t);

// The same timing run at a speed override (0..1]: every instant `speed`
// times as fast along the path - sdot scaled by speed, sddot by speed^2,
// the duration by 1/speed - as a robot controller's override does. Any
// torque row's velocity and acceleration parts shrink with it, so a
// timing that met its limits still does.
PathTiming slowed(const PathTiming &timing, double speed);

// The same timing with its sddot ramped instead of switched: s(t)
// averaged over the last `window` seconds (a moving-average filter - what
// a robot controller's acceleration smoothing, Fanuc's ACC2 or KUKA's jerk
// limit, does to a move).
//
// A time-optimal timing is bang-bang: sddot jumps between its extremes,
// so jerk (d sddot / dt) is unbounded - every switch is a knock through
// the gearboxes and a shake of the part. Averaged, sdot becomes the
// average of the old sdot over the window and sddot the average of the
// old sddot, so each jump turns into a ramp `window` long: jerk is at
// most (the jump) / window. The move takes `window` longer and still
// starts and ends at rest at the same ends; where the old one stayed
// within a speed or acceleration bound that is the same all along the
// path, the averages do too (anything else - torques, curved paths -
// needs checking: jerk_limited_path).
//
// Sampled every `step` seconds (at most; it divides the duration evenly):
// sdot exactly, s and sddot so that the result is consistent - x = sdot^2
// and u = the change of sdot across each step.
PathTiming smoothed(const PathTiming &timing, double window, double step = 0.002);

} // namespace robotarm
