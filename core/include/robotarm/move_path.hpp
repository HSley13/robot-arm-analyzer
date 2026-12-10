#pragma once

#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "robotarm/arm_config.hpp"
#include "robotarm/pick_planner.hpp"

namespace robotarm {

// A move as a geometric path through body poses, s from 0 (start) to 1
// (end), with how fast and how curved it is there - what time-optimal
// timing and the loads of a move need when the path isn't a straight line
// in joint space.
//
// Industrial robots know two kinds of move, and so does this:
//
//   * a joint move (ABB's MoveJ, KUKA's PTP): every joint goes from its
//     start to its end value in proportion - the simplest and fastest way
//     between two poses, but the tool's path between them is a curve
//     nobody planned (straight_path);
//   * a linear move (MoveL, LIN): the tool travels a straight line in
//     space, the joints doing whatever that takes - what approaching and
//     leaving a part needs, where a curve would knock it or the fixture
//     (gripper_line_path).
//
// Along any path q(s), the joints go q'(s)*sdot and accelerate q'(s)*sddot
// + q''(s)*sdot^2, so the torques stay A(s)*sddot + B(s)*sdot^2 + C(s)
// (time_optimal_path).

// One point of a path: the pose, and its first and second derivatives
// with respect to s (per unit s, per unit s^2).
struct PathPoint {
  BodyPose pose;
  BodyRates body_velocity;
  BodyRates body_acceleration;
  std::vector<double> arm_velocity;
  std::vector<double> arm_acceleration;
  double roll_velocity = 0.0;
  double roll_acceleration = 0.0;
};

// A path sampled on a grid of s (0 .. 1, increasing); between grid points,
// poses and derivatives are interpolated linearly - fine on a grid this
// fine, for paths that bend gently.
class MovePath {
public:
  MovePath() = default;
  MovePath(std::vector<double> grid, std::vector<PathPoint> points);

  const std::vector<double> &grid() const { return _grid; }
  const std::vector<PathPoint> &points() const { return _points; }
  bool empty() const { return _points.empty(); }
  const BodyPose &start() const { return _points.front().pose; }
  const BodyPose &end() const { return _points.back().pose; }

  PathPoint at(double s) const;

private:
  std::vector<double> _grid;
  std::vector<PathPoint> _points;
};

// A joint move from `from` to `to`: every degree of freedom in proportion
// (the waist the short way round), so q'' = 0 throughout.
PathPoint straight_path_point(const BodyPose &from, const BodyPose &to, double s);
MovePath straight_path(const BodyPose &from, const BodyPose &to, int segments = 100);

// A linear move of the gripper: the point `forward_offset` past the arm's
// flange along the hand (palm centered in the arm's plane, as a parallel
// gripper holds a part) goes in a straight line from where it is in
// `start` to `to_point`, the hand keeping `hand_angle` (radians in the
// arm's plane, 0 = level and forward, -pi/2 = pointing straight down) and
// the body (waist, lift, lean) staying exactly as in `start` - only the
// arm moves. Exact closed-form inverse kinematics at every grid point,
// each solution the one nearest the previous (the elbow never flips), so
// it needs a three-joint planar arm, and `to_point` in the arm's plane.
// Empty if any point of the line is out of reach or past a joint's travel.
std::optional<MovePath> gripper_line_path(const ArmConfig &config, const BodyGeometry &body, const BodyPose &start,
                                          const Eigen::Vector3d &to_point, double hand_angle,
                                          double forward_offset, int segments = 100);

// The arm's joint torques at a point of a path, travelling it at sdot and
// sddot, holding `payload_mass` - the full inverse dynamics, as
// StraightMove::torques (shoulder_lateral and mirrored as there).
Eigen::VectorXd path_torques(const ArmModel &arm, const std::vector<LinkInertial> &links, const BodyGeometry &body,
                             const PathPoint &point, double ds, double dds, double payload_mass,
                             double shoulder_lateral, bool mirrored = false);

// The same along a whole path, for repeated use (a cycle's loads).
class PathDynamics {
public:
  PathDynamics(const ArmConfig &config, const BodyGeometry &body, MovePath path, double payload_mass,
               double shoulder_lateral, bool mirrored = false);

  const MovePath &path() const { return _path; }
  Eigen::VectorXd torques(double s, double ds, double dds) const;

private:
  ArmModel _arm;
  std::vector<LinkInertial> _links;
  BodyGeometry _body;
  MovePath _path;
  double _mass;
  double _lateral;
  bool _mirrored;
};

// time_optimal_move for any path: the fastest timing on the path's own
// grid that keeps every arm joint under `load_limit` of its torque limit
// and every degree of freedom within its speed and acceleration limits.
TimedMove time_optimal_path(const ArmConfig &config, const BodyGeometry &body, const MovePath &path,
                            double payload_mass, double shoulder_lateral, const MotionLimits &limits,
                            double load_limit, bool mirrored = false);

// The same, also keeping every degree of freedom within its jerk limit
// (MotionLimits): the time-optimal timing smoothed (time_optimal.hpp) over
// the shortest window that brings the worst jerk within its limit - each
// switch of the bang-bang timing becomes a ramp, the move about a window
// longer. Averaging keeps any limit that is the same all along a straight
// path; where the path curves, or a joint's torque decides, the ramps can
// overstep one, so the result is checked against all of them and, if it
// does, the fastest timing slowed a few percent (as an override would)
// and smoothed again until it keeps them. The loads are the smoothed
// move's. With no jerk limit (or none the fastest move breaks): just
// time_optimal_path.
TimedMove jerk_limited_path(const ArmConfig &config, const BodyGeometry &body, const MovePath &path,
                            double payload_mass, double shoulder_lateral, const MotionLimits &limits,
                            double load_limit, bool mirrored = false);

} // namespace robotarm
