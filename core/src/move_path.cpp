#include "robotarm/move_path.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

#include "robotarm/dynamics.hpp"
#include "robotarm/units.hpp"

namespace robotarm {

namespace {

double wrap_angle(double angle) {
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle <= -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

double blend(double a, double b, double t) { return a + t * (b - a); }

std::vector<double> blend(const std::vector<double> &a, const std::vector<double> &b, double t) {
  std::vector<double> result(a.size());
  for (size_t i = 0; i < a.size(); i++) {
    result[i] = blend(a[i], i < b.size() ? b[i] : a[i], t);
  }
  return result;
}

BodyRates blend(const BodyRates &a, const BodyRates &b, double t) {
  return {blend(a.yaw, b.yaw, t), blend(a.hip_height, b.hip_height, t), blend(a.hip_bend, b.hip_bend, t)};
}

// The joint values (three planar joints) that put the flange at `tip`
// (arm frame) with the hand at `phi` (arm frame), nearest `near`, within
// the joints' travel - empty if there's none.
std::optional<std::vector<double>> nearest_ik(const ArmConfig &config, const Eigen::Vector2d &tip, double phi,
                                              const std::vector<double> &near) {
  const std::vector<double> offsets = {config.joints[0].dh.theta, config.joints[1].dh.theta,
                                       config.joints[2].dh.theta};
  std::optional<std::vector<double>> best;
  double best_distance = std::numeric_limits<double>::infinity();
  for (std::vector<double> q :
       planar_3r_ik(config.joints[0].dh.a, config.joints[1].dh.a, config.joints[2].dh.a, tip, phi, offsets)) {
    double distance = 0.0;
    bool within = true;
    for (size_t i = 0; i < 3; i++) {
      q[i] = near[i] + wrap_angle(q[i] - near[i]); // the same angle, the turn nearest where it was
      distance += (q[i] - near[i]) * (q[i] - near[i]);
      const double degrees = to_degrees(q[i]);
      within = within && degrees >= config.joints[i].min_degrees - 1e-6 && degrees <= config.joints[i].max_degrees + 1e-6;
    }
    if (within && distance < best_distance) {
      best = q;
      best_distance = distance;
    }
  }
  return best;
}

} // namespace

MovePath::MovePath(std::vector<double> grid, std::vector<PathPoint> points)
    : _grid(std::move(grid)), _points(std::move(points)) {
  assert(_grid.size() == _points.size());
  assert(_grid.size() >= 2);
}

PathPoint MovePath::at(double s) const {
  if (s <= _grid.front()) {
    return _points.front();
  }
  if (s >= _grid.back()) {
    return _points.back();
  }
  const size_t k =
      static_cast<size_t>(std::upper_bound(_grid.begin(), _grid.end(), s) - _grid.begin()) - 1;
  const double t = (s - _grid[k]) / (_grid[k + 1] - _grid[k]);
  const PathPoint &a = _points[k];
  const PathPoint &b = _points[k + 1];
  PathPoint point;
  // The yaw the short way from a to b, as the path went.
  point.pose.yaw = a.pose.yaw + t * wrap_angle(b.pose.yaw - a.pose.yaw);
  point.pose.hip_height = blend(a.pose.hip_height, b.pose.hip_height, t);
  point.pose.hip_bend = blend(a.pose.hip_bend, b.pose.hip_bend, t);
  point.pose.hand_roll = blend(a.pose.hand_roll, b.pose.hand_roll, t);
  point.pose.arm = blend(a.pose.arm, b.pose.arm, t);
  point.body_velocity = blend(a.body_velocity, b.body_velocity, t);
  point.body_acceleration = blend(a.body_acceleration, b.body_acceleration, t);
  point.arm_velocity = blend(a.arm_velocity, b.arm_velocity, t);
  point.arm_acceleration = blend(a.arm_acceleration, b.arm_acceleration, t);
  point.roll_velocity = blend(a.roll_velocity, b.roll_velocity, t);
  point.roll_acceleration = blend(a.roll_acceleration, b.roll_acceleration, t);
  return point;
}

PathPoint straight_path_point(const BodyPose &from, const BodyPose &to, double s) {
  PathPoint point;
  const BodyRates change{wrap_angle(to.yaw - from.yaw), to.hip_height - from.hip_height, to.hip_bend - from.hip_bend};
  point.pose.yaw = from.yaw + s * change.yaw;
  point.pose.hip_height = from.hip_height + s * change.hip_height;
  point.pose.hip_bend = from.hip_bend + s * change.hip_bend;
  point.pose.hand_roll = from.hand_roll + s * (to.hand_roll - from.hand_roll);
  point.body_velocity = change;
  point.roll_velocity = to.hand_roll - from.hand_roll;
  const size_t n = from.arm.size();
  point.pose.arm.resize(n);
  point.arm_velocity.assign(n, 0.0);
  point.arm_acceleration.assign(n, 0.0);
  for (size_t i = 0; i < n; i++) {
    const double delta = i < to.arm.size() ? to.arm[i] - from.arm[i] : 0.0;
    point.pose.arm[i] = from.arm[i] + s * delta;
    point.arm_velocity[i] = delta;
  }
  return point;
}

MovePath straight_path(const BodyPose &from, const BodyPose &to, int segments) {
  std::vector<double> grid;
  std::vector<PathPoint> points;
  for (int k = 0; k <= segments; k++) {
    const double s = static_cast<double>(k) / static_cast<double>(segments);
    grid.push_back(s);
    points.push_back(straight_path_point(from, to, s));
  }
  // Exactly at the end pose (s * change can miss it by a rounding error).
  points.back().pose.arm = to.arm;
  points.back().pose.hip_height = to.hip_height;
  points.back().pose.hip_bend = to.hip_bend;
  points.back().pose.hand_roll = to.hand_roll;
  return MovePath(std::move(grid), std::move(points));
}

std::optional<MovePath> gripper_line_path(const ArmConfig &config, const BodyGeometry &body, const BodyPose &start,
                                          const Eigen::Vector3d &to_point, double hand_angle,
                                          double forward_offset, int segments) {
  if (!is_planar_3r(config) || start.arm.size() != 3) {
    return std::nullopt;
  }
  const Eigen::Vector3d from_point = grip_point_in_world(config, body, start, 0.0, forward_offset);
  // Both ends in the arm's plane: the torso's x (forward) and the height.
  const double c = std::cos(start.yaw);
  const double sn = std::sin(start.yaw);
  if (std::abs(to_point.x() * sn + to_point.z() * c - body.shoulder_lateral) > 1e-3) {
    return std::nullopt; // off to the side - only the waist could get there
  }
  const Eigen::Vector2d from_plane(from_point.x() * c - from_point.z() * sn, from_point.y());
  const Eigen::Vector2d to_plane(to_point.x() * c - to_point.z() * sn, to_point.y());
  const Eigen::Vector2d shoulder = shoulder_in_plane(body, start.hip_height, start.hip_bend);
  const Eigen::Vector2d hand(std::cos(hand_angle), std::sin(hand_angle));
  const double phi_arm = hand_angle + start.hip_bend;

  // The joints that put the gripper's point at s along the line.
  auto joints_at = [&](double s, const std::vector<double> &near) {
    const Eigen::Vector2d grip = from_plane + s * (to_plane - from_plane);
    const Eigen::Vector2d tip = Eigen::Rotation2Dd(start.hip_bend) * (grip - forward_offset * hand - shoulder);
    return nearest_ik(config, tip, phi_arm, near);
  };

  // Central differences of exact solutions: q', q'' per unit s.
  constexpr double h = 1e-4;
  std::vector<double> grid;
  std::vector<PathPoint> points;
  std::vector<double> previous = start.arm;
  for (int k = 0; k <= segments; k++) {
    const double s = static_cast<double>(k) / static_cast<double>(segments);
    const std::optional<std::vector<double>> q = joints_at(s, previous);
    if (!q) {
      return std::nullopt;
    }
    const std::optional<std::vector<double>> before = joints_at(s - h, *q);
    const std::optional<std::vector<double>> after = joints_at(s + h, *q);
    if (!before || !after) {
      return std::nullopt;
    }
    PathPoint point;
    point.pose = start;
    point.pose.arm = *q;
    point.arm_velocity.resize(3);
    point.arm_acceleration.resize(3);
    for (size_t i = 0; i < 3; i++) {
      point.arm_velocity[i] = ((*after)[i] - (*before)[i]) / (2.0 * h);
      point.arm_acceleration[i] = ((*after)[i] - 2.0 * (*q)[i] + (*before)[i]) / (h * h);
    }
    grid.push_back(s);
    points.push_back(point);
    previous = *q;
  }
  return MovePath(std::move(grid), std::move(points));
}

Eigen::VectorXd path_torques(const ArmModel &arm, const std::vector<LinkInertial> &links, const BodyGeometry &body,
                             const PathPoint &point, double ds, double dds, double payload_mass,
                             double shoulder_lateral, bool mirrored) {
  const size_t n = point.pose.arm.size();
  std::vector<double> q_dot(n), q_ddot(n);
  for (size_t i = 0; i < n; i++) {
    q_dot[i] = point.arm_velocity[i] * ds;
    q_ddot[i] = point.arm_velocity[i] * dds + point.arm_acceleration[i] * ds * ds;
  }
  const BodyRates &v = point.body_velocity;
  const BodyRates &a = point.body_acceleration;
  const BodyRates velocity{v.yaw * ds, v.hip_height * ds, v.hip_bend * ds};
  const BodyRates acceleration{v.yaw * dds + a.yaw * ds * ds, v.hip_height * dds + a.hip_height * ds * ds,
                               v.hip_bend * dds + a.hip_bend * ds * ds};
  const double bend = point.pose.hip_bend;
  const BaseMotion base = shoulder_motion(body, bend, velocity, acceleration, shoulder_lateral, mirrored);
  // Gravity in the arm's frame: the world's turned by the lean (as
  // ArmController::gravity()).
  const Eigen::Vector3d gravity(9.81 * std::sin(bend), -9.81 * std::cos(bend), 0.0);
  return inverse_dynamics(arm, point.pose.arm, q_dot, q_ddot, links, payload_mass, gravity, base);
}

PathDynamics::PathDynamics(const ArmConfig &config, const BodyGeometry &body, MovePath path, double payload_mass,
                           double shoulder_lateral, bool mirrored)
    : _arm(to_arm_model(config)), _links(to_link_inertials(config)), _body(body), _path(std::move(path)),
      _mass(payload_mass), _lateral(shoulder_lateral), _mirrored(mirrored) {}

Eigen::VectorXd PathDynamics::torques(double s, double ds, double dds) const {
  return path_torques(_arm, _links, _body, _path.at(s), ds, dds, _mass, _lateral, _mirrored);
}

namespace {

// Keeps the worst |torque| / limit seen in `loads`.
void note_loads(const ArmConfig &config, const Eigen::VectorXd &tau, double t, MoveLoads &loads) {
  for (size_t i = 0; i < config.joints.size(); i++) {
    const double limit = config.joints[i].torque_limit;
    const double torque = std::abs(tau(static_cast<Eigen::Index>(i)));
    if (limit > 0.0 && torque / limit > loads.peak_load_ratio) {
      loads.peak_load_ratio = torque / limit;
      loads.worst_joint = i;
      loads.worst_torque = torque;
      loads.worst_time = t;
    }
  }
}

constexpr double kStill = 1e-12; // a rate this small is no motion at all

// One degree of freedom at a path point: how fast it changes per unit s,
// how that changes, and its limits.
struct Dof {
  double velocity;
  double acceleration;
  double max_speed;
  double max_acceleration;
  double max_jerk; // 0: none
};

std::vector<Dof> dofs_at(const PathPoint &point, const MotionLimits &limits) {
  std::vector<Dof> dofs = {
      {point.body_velocity.yaw, point.body_acceleration.yaw, limits.body_speed.yaw, limits.body_acceleration.yaw,
       limits.body_jerk.yaw},
      {point.body_velocity.hip_height, point.body_acceleration.hip_height, limits.body_speed.hip_height,
       limits.body_acceleration.hip_height, limits.body_jerk.hip_height},
      {point.body_velocity.hip_bend, point.body_acceleration.hip_bend, limits.body_speed.hip_bend,
       limits.body_acceleration.hip_bend, limits.body_jerk.hip_bend},
      {point.roll_velocity, point.roll_acceleration, limits.roll_speed, limits.roll_acceleration, limits.roll_jerk}};
  for (size_t i = 0; i < point.arm_velocity.size(); i++) {
    dofs.push_back({point.arm_velocity[i], point.arm_acceleration[i], limits.joint_speed, limits.joint_acceleration,
                    limits.joint_jerk});
  }
  return dofs;
}

// A path's time-optimal problem: each grid point's torque rows (torque =
// a*sddot + b*sdot^2 + c) and full constraints, and the worst joint
// holding still anywhere on it.
struct PathProblem {
  bool moves = false;
  std::vector<Eigen::VectorXd> a, b, c;
  std::vector<PathConstraints> constraints;
  MoveLoads at_rest;
};

PathProblem path_problem(const ArmConfig &config, const BodyGeometry &body, const MovePath &path,
                         double payload_mass, double shoulder_lateral, const MotionLimits &limits, double load_limit,
                         bool mirrored) {
  constexpr double kNone = std::numeric_limits<double>::infinity();
  const size_t n = config.joints.size();
  const ArmModel arm = to_arm_model(config);
  const std::vector<LinkInertial> links = to_link_inertials(config);

  PathProblem problem;
  for (const PathPoint &point : path.points()) {
    for (const Dof &dof : dofs_at(point, limits)) {
      problem.moves = problem.moves || std::abs(dof.velocity) > kStill || std::abs(dof.acceleration) > kStill;
    }
  }
  if (!problem.moves) {
    return problem;
  }
  for (size_t k = 0; k < path.grid().size(); k++) {
    const PathPoint &point = path.points()[k];
    const Eigen::VectorXd c = path_torques(arm, links, body, point, 0.0, 0.0, payload_mass, shoulder_lateral, mirrored);
    const Eigen::VectorXd a =
        path_torques(arm, links, body, point, 0.0, 1.0, payload_mass, shoulder_lateral, mirrored) - c;
    const Eigen::VectorXd b =
        path_torques(arm, links, body, point, 1.0, 0.0, payload_mass, shoulder_lateral, mirrored) - c;
    note_loads(config, c, path.grid()[k], problem.at_rest);
    problem.a.push_back(a);
    problem.b.push_back(b);
    problem.c.push_back(c);

    // Each joint's torque, then the motion limits: a speed limit is one on
    // sdot^2 (the tightest counts); an acceleration limit is one on sddot
    // where the path is straight in that degree of freedom (again the
    // tightest), and its own row where it curves (q'' * sdot^2 adds in).
    std::vector<double> ra, rb, rc, lower, upper;
    for (size_t i = 0; i < n; i++) {
      const Eigen::Index j = static_cast<Eigen::Index>(i);
      const double limit = config.joints[i].torque_limit;
      ra.push_back(a(j));
      rb.push_back(b(j));
      rc.push_back(c(j));
      lower.push_back(limit > 0.0 ? -load_limit * limit : -kNone);
      upper.push_back(limit > 0.0 ? load_limit * limit : kNone);
    }
    double max_x = kNone;
    double max_dds = kNone;
    for (const Dof &dof : dofs_at(point, limits)) {
      if (std::abs(dof.velocity) > kStill) {
        max_x = std::min(max_x, (dof.max_speed / dof.velocity) * (dof.max_speed / dof.velocity));
      }
      if (std::abs(dof.acceleration) <= kStill) {
        if (std::abs(dof.velocity) > kStill) {
          max_dds = std::min(max_dds, dof.max_acceleration / std::abs(dof.velocity));
        }
      } else {
        ra.push_back(dof.velocity);
        rb.push_back(dof.acceleration);
        rc.push_back(0.0);
        lower.push_back(-dof.max_acceleration);
        upper.push_back(dof.max_acceleration);
      }
    }
    if (std::isfinite(max_x)) {
      ra.push_back(0.0);
      rb.push_back(1.0);
      rc.push_back(0.0);
      lower.push_back(-kNone);
      upper.push_back(max_x);
    }
    if (std::isfinite(max_dds)) {
      ra.push_back(1.0);
      rb.push_back(0.0);
      rc.push_back(0.0);
      lower.push_back(-max_dds);
      upper.push_back(max_dds);
    }
    PathConstraints rows;
    rows.a = Eigen::Map<Eigen::VectorXd>(ra.data(), static_cast<Eigen::Index>(ra.size()));
    rows.b = Eigen::Map<Eigen::VectorXd>(rb.data(), static_cast<Eigen::Index>(rb.size()));
    rows.c = Eigen::Map<Eigen::VectorXd>(rc.data(), static_cast<Eigen::Index>(rc.size()));
    rows.lower = Eigen::Map<Eigen::VectorXd>(lower.data(), static_cast<Eigen::Index>(lower.size()));
    rows.upper = Eigen::Map<Eigen::VectorXd>(upper.data(), static_cast<Eigen::Index>(upper.size()));
    problem.constraints.push_back(rows);
  }
  return problem;
}

// Done before it starts: a move where nothing moves.
TimedMove standing_move() {
  TimedMove result;
  result.ok = true;
  result.timing.ok = true;
  result.timing.s = {0.0, 1.0};
  result.timing.x = {0.0, 0.0};
  result.timing.u = {0.0};
  result.timing.times = {0.0, 0.0};
  return result;
}

TimedMove solve(const ArmConfig &config, const MovePath &path, const PathProblem &problem) {
  TimedMove result;
  result.timing = time_optimal_timing(path.grid(), problem.constraints);
  result.ok = result.timing.ok;
  if (!result.ok) {
    result.loads = problem.at_rest;
    result.loads.worst_time = 0.0; // that was s along the way, not a time - there's no timing
    return result;
  }
  // The loads along it come free: each segment's torques at its two ends,
  // with the sddot it uses and the sdot^2 there.
  const PathTiming &timing = result.timing;
  result.time_optimal_seconds = timing.duration();
  for (size_t k = 0; k + 1 < path.grid().size(); k++) {
    for (const size_t end : {k, k + 1}) {
      note_loads(config, problem.a[end] * timing.u[k] + problem.b[end] * timing.x[end] + problem.c[end],
                 timing.times[end], result.loads);
    }
  }
  return result;
}

// How much of its limits a timing (on any grid - a smoothed one's own)
// uses along a path: the worst degree of freedom's jerk, and speed or
// acceleration, as a fraction of its limit, and the joints' loads (torques
// from the problem's rows, interpolated between the path's grid points).
// Each segment's sddot is checked at both of its ends, as the solver's;
// jerk is the change of a degree of freedom's acceleration from one
// segment's middle to the next.
struct Usage {
  double jerk = 0.0;
  double motion = 0.0;
  MoveLoads loads;
};

Usage usage(const ArmConfig &config, const MovePath &path, const PathProblem &problem, const PathTiming &timing,
            const MotionLimits &limits) {
  const std::vector<double> &grid = path.grid();
  auto torques = [&](double s, double dds, double x) {
    const size_t k = std::min<size_t>(
        static_cast<size_t>(std::upper_bound(grid.begin(), grid.end(), s) - grid.begin()), grid.size() - 1);
    const size_t i = k == 0 ? 0 : k - 1;
    const double t = grid[k] > grid[i] ? std::clamp((s - grid[i]) / (grid[k] - grid[i]), 0.0, 1.0) : 0.0;
    auto lerp = [&](const std::vector<Eigen::VectorXd> &rows) { return ((1.0 - t) * rows[i] + t * rows[k]).eval(); };
    return (lerp(problem.a) * dds + lerp(problem.b) * x + lerp(problem.c)).eval();
  };

  Usage use;
  const size_t segments = timing.u.size();
  std::vector<std::vector<Dof>> at_ends;
  for (size_t k = 0; k <= segments; k++) {
    at_ends.push_back(dofs_at(path.at(timing.s[k]), limits));
  }
  std::vector<double> previous;
  double previous_mid = 0.0;
  for (size_t k = 0; k < segments; k++) {
    const double u = timing.u[k];
    for (const size_t end : {k, k + 1}) {
      const double x = timing.x[end];
      note_loads(config, torques(timing.s[end], u, x), timing.times[end], use.loads);
      for (const Dof &dof : at_ends[end]) {
        use.motion = std::max(use.motion, std::abs(dof.velocity) * std::sqrt(x) / dof.max_speed);
        use.motion = std::max(use.motion, std::abs(dof.velocity * u + dof.acceleration * x) / dof.max_acceleration);
      }
    }
    // Each degree of freedom's acceleration across the segment's middle.
    const std::vector<Dof> mid = dofs_at(path.at(0.5 * (timing.s[k] + timing.s[k + 1])), limits);
    const double x = 0.5 * (timing.x[k] + timing.x[k + 1]);
    const double t = 0.5 * (timing.times[k] + timing.times[k + 1]);
    std::vector<double> acceleration;
    for (const Dof &dof : mid) {
      acceleration.push_back(dof.velocity * u + dof.acceleration * x);
    }
    if (!previous.empty() && t > previous_mid) {
      for (size_t i = 0; i < mid.size(); i++) {
        if (mid[i].max_jerk > 0.0) {
          use.jerk = std::max(use.jerk, std::abs(acceleration[i] - previous[i]) / (t - previous_mid) / mid[i].max_jerk);
        }
      }
    }
    previous = std::move(acceleration);
    previous_mid = t;
  }
  return use;
}

} // namespace

TimedMove time_optimal_path(const ArmConfig &config, const BodyGeometry &body, const MovePath &path,
                            double payload_mass, double shoulder_lateral, const MotionLimits &limits,
                            double load_limit, bool mirrored) {
  const PathProblem problem =
      path_problem(config, body, path, payload_mass, shoulder_lateral, limits, load_limit, mirrored);
  return problem.moves ? solve(config, path, problem) : standing_move();
}

TimedMove jerk_limited_path(const ArmConfig &config, const BodyGeometry &body, const MovePath &path,
                            double payload_mass, double shoulder_lateral, const MotionLimits &limits,
                            double load_limit, bool mirrored) {
  const PathProblem problem =
      path_problem(config, body, path, payload_mass, shoulder_lateral, limits, load_limit, mirrored);
  if (!problem.moves) {
    return standing_move();
  }
  const TimedMove fast = solve(config, path, problem);
  if (!fast.ok) {
    return fast;
  }
  const Usage bang_bang = usage(config, path, problem, fast.timing, limits);
  if (bang_bang.jerk <= 1.0) {
    return fast; // no limit, or none it breaks
  }
  // What the fastest move itself reaches (its limits, give or take the
  // solver's rounding) is what the smoothed one may.
  const double motion_cap = std::max(1.0, bang_bang.motion) + 1e-3;
  const double load_cap = std::max(load_limit, bang_bang.loads.peak_load_ratio) + 1e-3;

  // The window: jerk falls about as 1 / window, so window * jerk lands
  // near the shortest one within the limit in a step or two. Start from
  // the longest time any degree of freedom takes to reach full
  // acceleration at its jerk limit.
  double window = 0.0;
  for (const Dof &dof : dofs_at(path.points().front(), limits)) {
    if (dof.max_jerk > 0.0) {
      window = std::max(window, dof.max_acceleration / dof.max_jerk);
    }
  }
  double speed = 1.0;
  for (int attempt = 0; attempt < 80; attempt++, speed *= 0.97) {
    const PathTiming base = slowed(fast.timing, speed);
    double shortest = std::numeric_limits<double>::infinity();
    TimedMove best;
    for (int i = 0; i < 10 && window > 0.0; i++) {
      const PathTiming candidate = smoothed(base, window);
      const Usage use = usage(config, path, problem, candidate, limits);
      if (use.jerk <= 1.0 && window < shortest) {
        shortest = window;
        best.ok = use.motion <= motion_cap && use.loads.peak_load_ratio <= load_cap;
        best.timing = candidate;
        best.loads = use.loads;
        best.time_optimal_seconds = fast.time_optimal_seconds;
      }
      const double next = window * std::max(use.jerk, 0.25) * 1.01;
      if (std::abs(next - window) < 1e-4) {
        break;
      }
      window = next;
    }
    if (best.ok) {
      return best;
    }
    // The ramps break a torque or motion limit (a curved or torque-bound
    // move), or no window was short enough: a little slower, as an
    // override would, and again.
    if (std::isfinite(shortest)) {
      window = shortest;
    }
  }
  return fast; // not reached in practice: slowed enough, the averages keep every limit
}

} // namespace robotarm
