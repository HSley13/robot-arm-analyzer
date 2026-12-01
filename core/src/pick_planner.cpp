#include "robotarm/pick_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "robotarm/arm_model.hpp"
#include "robotarm/dynamics.hpp"
#include "robotarm/inverse_kinematics.hpp"
#include "robotarm/statics.hpp"
#include "robotarm/trajectory.hpp"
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

std::string joint_label(const ArmConfig &config, size_t index) {
  if (index < config.joints.size() && !config.joints[index].name.empty()) {
    return config.joints[index].name;
  }
  return "joint " + std::to_string(index + 1);
}

} // namespace

std::vector<std::vector<double>> planar_3r_ik(double a1, double a2, double a3, const Eigen::Vector2d &tip,
                                              double phi, const std::vector<double> &theta_offsets) {
  std::vector<std::vector<double>> solutions;

  // Step back from the tip along the hand to the wrist point.
  const Eigen::Vector2d wrist = tip - a3 * Eigen::Vector2d(std::cos(phi), std::sin(phi));

  // Two-link problem for the wrist point: law of cosines for the elbow.
  const double cos_elbow = (wrist.squaredNorm() - a1 * a1 - a2 * a2) / (2.0 * a1 * a2);
  constexpr double kTolerance = 1e-9;
  if (cos_elbow > 1.0 + kTolerance || cos_elbow < -1.0 - kTolerance) {
    return solutions; // wrist point out of the first two links' reach
  }
  const double elbow_magnitude = std::acos(std::clamp(cos_elbow, -1.0, 1.0));

  const double offset1 = theta_offsets.size() > 0 ? theta_offsets[0] : 0.0;
  const double offset2 = theta_offsets.size() > 1 ? theta_offsets[1] : 0.0;
  const double offset3 = theta_offsets.size() > 2 ? theta_offsets[2] : 0.0;

  for (int sign = 1; sign >= -1; sign -= 2) {
    const double elbow = sign * elbow_magnitude;
    // Shoulder: direction to the wrist, minus the angle the elbow bend
    // adds between the upper arm and that direction.
    const double shoulder = std::atan2(wrist.y(), wrist.x()) -
                            std::atan2(a2 * std::sin(elbow), a1 + a2 * std::cos(elbow));
    const double wrist_angle = phi - shoulder - elbow;

    solutions.push_back({wrap_angle(shoulder - offset1), wrap_angle(elbow - offset2), wrap_angle(wrist_angle - offset3)});
    if (elbow_magnitude < 1e-9) {
      break; // arm fully stretched: both "elbow ways" are the same pose
    }
  }
  return solutions;
}

std::optional<double> yaw_to_place_point_in_plane(const Eigen::Vector3d &point, double plane_offset, double &forward) {
  const double radius = std::hypot(point.x(), point.z());
  if (radius < std::abs(plane_offset) + 1e-9) {
    return std::nullopt;
  }
  forward = std::sqrt(radius * radius - plane_offset * plane_offset);

  // In the torso frame the point is at angle atan2(plane_offset, forward)
  // in the x-z plane; turning the torso by yaw moves that to
  // (that angle - yaw) in the world, which must equal the point's own
  // world angle. (Yaw is a right-handed turn about +Y, as in the 3D view.)
  const double local_angle = std::atan2(plane_offset, forward);
  const double world_angle = std::atan2(point.z(), point.x());
  return wrap_angle(local_angle - world_angle);
}

bool is_planar_3r(const ArmConfig &config) {
  if (config.joints.size() != 3) {
    return false;
  }
  for (const JointConfig &joint : config.joints) {
    if (joint.dh.type != JointType::Revolute || std::abs(joint.dh.alpha) > 1e-9 || std::abs(joint.dh.d) > 1e-9) {
      return false;
    }
  }
  return true;
}

Eigen::Vector2d shoulder_in_plane(const BodyGeometry &body, double hip_height, double hip_bend) {
  return {body.hip_to_shoulder * std::sin(hip_bend), hip_height + body.hip_to_shoulder * std::cos(hip_bend)};
}

BaseMotion shoulder_motion(const BodyGeometry &body, double hip_bend, const BodyRates &velocity,
                           const BodyRates &acceleration, double shoulder_lateral, bool mirrored) {
  // In the torso's frame (x forward, y up, z lateral), which turns with
  // the waist at w = (0, yaw rate, 0): the shoulder sits at
  // s = (L sin b, h + L cos b, lateral), and the lean turns the arm by -b
  // about z.
  const double length = body.hip_to_shoulder;
  const double sin_b = std::sin(hip_bend);
  const double cos_b = std::cos(hip_bend);
  const double b_dot = velocity.hip_bend;
  const double b_ddot = acceleration.hip_bend;
  const double yaw_dot = velocity.yaw;
  const double yaw_ddot = acceleration.yaw;

  const Eigen::Vector3d s(length * sin_b, 0.0, shoulder_lateral); // height doesn't enter w x s
  const Eigen::Vector3d s_dot(length * cos_b * b_dot, velocity.hip_height - length * sin_b * b_dot, 0.0);
  const Eigen::Vector3d s_ddot(length * (cos_b * b_ddot - sin_b * b_dot * b_dot),
                               acceleration.hip_height - length * (sin_b * b_ddot + cos_b * b_dot * b_dot), 0.0);
  const Eigen::Vector3d w(0.0, yaw_dot, 0.0);
  const Eigen::Vector3d w_dot(0.0, yaw_ddot, 0.0);

  // The shoulder's acceleration seen from the turning torso frame.
  const Eigen::Vector3d accel = s_ddot + w_dot.cross(s) + w.cross(w.cross(s)) + 2.0 * w.cross(s_dot);
  // The arm's angular velocity: the waist's turn plus the lean (-b about
  // the torso's z, which the waist carries round).
  const Eigen::Vector3d z(0.0, 0.0, 1.0);
  const Eigen::Vector3d omega = w - b_dot * z;
  const Eigen::Vector3d omega_dot = w_dot - b_ddot * z + w.cross(-b_dot * z);

  // Into the arm's frame: the torso's turned by +b about z.
  const Eigen::Matrix3d to_arm = Eigen::AngleAxisd(hip_bend, z).toRotationMatrix();
  BaseMotion base;
  base.linear_acceleration = to_arm * accel;
  base.angular_velocity = to_arm * omega;
  base.angular_acceleration = to_arm * omega_dot;
  if (mirrored) {
    // A reflection z -> -z: a position-like vector flips its z, an
    // axis-like one (angular velocity) everything but its z.
    base.linear_acceleration.z() = -base.linear_acceleration.z();
    base.angular_velocity.head<2>() = -base.angular_velocity.head<2>();
    base.angular_acceleration.head<2>() = -base.angular_acceleration.head<2>();
  }
  return base;
}

namespace {

// A move along the straight line from `from` to `to`, every degree of
// freedom together - its arm's torques at any point s (0..1) of the way,
// going sdot and sddot along it.
class StraightMove {
public:
  StraightMove(const ArmConfig &config, const BodyGeometry &body, const BodyPose &from, const BodyPose &to,
               double payload_mass, double shoulder_lateral, bool mirrored)
      : _arm(to_arm_model(config)), _links(to_link_inertials(config)), _body(body), _mass(payload_mass),
        _lateral(shoulder_lateral), _mirrored(mirrored), _bend(from.hip_bend),
        _body_change{wrap_angle(to.yaw - from.yaw), to.hip_height - from.hip_height, to.hip_bend - from.hip_bend},
        _roll_change(to.hand_roll - from.hand_roll) {
    const size_t n = config.joints.size();
    _start.assign(n, 0.0);
    _change.assign(n, 0.0);
    for (size_t i = 0; i < n; i++) {
      _start[i] = i < from.arm.size() ? from.arm[i] : 0.0;
      _change[i] = (i < from.arm.size() && i < to.arm.size()) ? to.arm[i] - from.arm[i] : 0.0;
    }
  }

  const BodyRates &body_change() const { return _body_change; }
  const std::vector<double> &arm_change() const { return _change; }
  double roll_change() const { return _roll_change; }

  Eigen::VectorXd torques(double s, double ds, double dds) const {
    const size_t n = _start.size();
    std::vector<double> q(n), q_dot(n), q_ddot(n);
    for (size_t i = 0; i < n; i++) {
      q[i] = _start[i] + s * _change[i];
      q_dot[i] = ds * _change[i];
      q_ddot[i] = dds * _change[i];
    }
    const double bend = _bend + s * _body_change.hip_bend;
    const BodyRates velocity{ds * _body_change.yaw, ds * _body_change.hip_height, ds * _body_change.hip_bend};
    const BodyRates acceleration{dds * _body_change.yaw, dds * _body_change.hip_height,
                                 dds * _body_change.hip_bend};
    const BaseMotion base = shoulder_motion(_body, bend, velocity, acceleration, _lateral, _mirrored);
    // Gravity in the arm's frame: the world's turned by the lean (as
    // ArmController::gravity()).
    const Eigen::Vector3d gravity(9.81 * std::sin(bend), -9.81 * std::cos(bend), 0.0);
    return inverse_dynamics(_arm, q, q_dot, q_ddot, _links, _mass, gravity, base);
  }

private:
  ArmModel _arm;
  std::vector<LinkInertial> _links;
  BodyGeometry _body;
  double _mass;
  double _lateral;
  bool _mirrored;
  double _bend;
  BodyRates _body_change;
  double _roll_change;
  std::vector<double> _start;
  std::vector<double> _change;
};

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

// The tightest of a set of per-degree-of-freedom limits along a path that
// moves each one by `change` per unit of s: the largest |sdot| (or
// |sddot|) that keeps every one of them within its own.
void tighten(double change, double limit, double &path_limit) {
  if (std::abs(change) > 1e-12) {
    path_limit = std::min(path_limit, limit / std::abs(change));
  }
}

} // namespace

MoveLoads check_move_loads(const ArmConfig &config, const BodyGeometry &body, const BodyPose &from,
                           const BodyPose &to, double duration, double payload_mass, double shoulder_lateral,
                           bool mirrored, int samples) {
  const StraightMove move(config, body, from, to, payload_mass, shoulder_lateral, mirrored);
  MoveLoads loads;
  for (int k = 0; k <= samples; k++) {
    const double t = duration * static_cast<double>(k) / static_cast<double>(samples);
    const Easing easing = minimum_jerk(duration > 0.0 ? t / duration : 1.0);
    const double rate = duration > 0.0 ? easing.ds / duration : 0.0;
    const double accel = duration > 0.0 ? easing.dds / (duration * duration) : 0.0;
    note_loads(config, move.torques(easing.s, rate, accel), t, loads);
  }
  return loads;
}

MoveLoads check_move_loads(const ArmConfig &config, const BodyGeometry &body, const BodyPose &from,
                           const BodyPose &to, const PathTiming &timing, double payload_mass,
                           double shoulder_lateral, bool mirrored, int samples) {
  const StraightMove move(config, body, from, to, payload_mass, shoulder_lateral, mirrored);
  MoveLoads loads;
  for (int k = 0; k <= samples; k++) {
    const double t = timing.duration() * static_cast<double>(k) / static_cast<double>(samples);
    const PathState state = sample(timing, t);
    note_loads(config, move.torques(state.s, state.ds, state.dds), t, loads);
  }
  return loads;
}

TimedMove time_optimal_move(const ArmConfig &config, const BodyGeometry &body, const BodyPose &from,
                            const BodyPose &to, double payload_mass, double shoulder_lateral,
                            const MotionLimits &limits, double load_limit, bool mirrored, int segments) {
  const StraightMove move(config, body, from, to, payload_mass, shoulder_lateral, mirrored);
  const size_t n = config.joints.size();

  // The line moves every degree of freedom in proportion, so each one's
  // speed and acceleration limit is a limit on sdot and sddot - the
  // tightest of them is the only one that matters.
  constexpr double kNone = std::numeric_limits<double>::infinity();
  double max_ds = kNone;
  double max_dds = kNone;
  tighten(move.body_change().yaw, limits.body_speed.yaw, max_ds);
  tighten(move.body_change().hip_height, limits.body_speed.hip_height, max_ds);
  tighten(move.body_change().hip_bend, limits.body_speed.hip_bend, max_ds);
  tighten(move.roll_change(), limits.roll_speed, max_ds);
  tighten(move.body_change().yaw, limits.body_acceleration.yaw, max_dds);
  tighten(move.body_change().hip_height, limits.body_acceleration.hip_height, max_dds);
  tighten(move.body_change().hip_bend, limits.body_acceleration.hip_bend, max_dds);
  tighten(move.roll_change(), limits.roll_acceleration, max_dds);
  for (const double change : move.arm_change()) {
    tighten(change, limits.joint_speed, max_ds);
    tighten(change, limits.joint_acceleration, max_dds);
  }

  TimedMove result;
  if (!std::isfinite(max_ds)) {
    // Nothing moves: done before it starts.
    result.ok = true;
    result.timing.ok = true;
    result.timing.s = {0.0, 1.0};
    result.timing.x = {0.0, 0.0};
    result.timing.u = {0.0};
    result.timing.times = {0.0, 0.0};
    return result;
  }

  std::vector<double> grid;
  std::vector<PathConstraints> constraints;
  std::vector<Eigen::VectorXd> a_rows, b_rows, c_rows;
  MoveLoads at_rest; // the worst joint holding still anywhere on the way
  for (int k = 0; k <= segments; k++) {
    const double s = static_cast<double>(k) / static_cast<double>(segments);
    const Eigen::VectorXd c = move.torques(s, 0.0, 0.0);
    const Eigen::VectorXd a = move.torques(s, 0.0, 1.0) - c;
    const Eigen::VectorXd b = move.torques(s, 1.0, 0.0) - c;
    note_loads(config, c, s, at_rest);
    a_rows.push_back(a);
    b_rows.push_back(b);
    c_rows.push_back(c);

    PathConstraints rows;
    const Eigen::Index count = static_cast<Eigen::Index>(n) + 2;
    rows.a = Eigen::VectorXd::Zero(count);
    rows.b = Eigen::VectorXd::Zero(count);
    rows.c = Eigen::VectorXd::Zero(count);
    rows.lower = Eigen::VectorXd::Constant(count, -kNone);
    rows.upper = Eigen::VectorXd::Constant(count, kNone);
    for (size_t i = 0; i < n; i++) {
      const Eigen::Index j = static_cast<Eigen::Index>(i);
      const double limit = config.joints[i].torque_limit;
      rows.a(j) = a(j);
      rows.b(j) = b(j);
      rows.c(j) = c(j);
      if (limit > 0.0) {
        rows.lower(j) = -load_limit * limit;
        rows.upper(j) = load_limit * limit;
      }
    }
    rows.b(count - 2) = 1.0; // sdot^2 <= max_ds^2
    rows.upper(count - 2) = max_ds * max_ds;
    rows.a(count - 1) = 1.0; // |sddot| <= max_dds
    rows.lower(count - 1) = -max_dds;
    rows.upper(count - 1) = max_dds;

    grid.push_back(s);
    constraints.push_back(rows);
  }

  result.timing = time_optimal_timing(grid, constraints);
  result.ok = result.timing.ok;
  if (!result.ok) {
    result.loads = at_rest;
    result.loads.worst_time = 0.0; // that was s along the way, not a time - there's no timing
    return result;
  }
  // The loads along it come free: each segment's torques at its two ends,
  // with the sddot it uses and the sdot^2 there.
  const PathTiming &timing = result.timing;
  for (size_t k = 0; k + 1 < grid.size(); k++) {
    for (const size_t end : {k, k + 1}) {
      note_loads(config, a_rows[end] * timing.u[k] + b_rows[end] * timing.x[end] + c_rows[end], timing.times[end],
                 result.loads);
    }
  }
  return result;
}

namespace {

std::vector<JointLimit> limits_of(const ArmConfig &config) {
  std::vector<JointLimit> limits;
  for (const JointConfig &joint : config.joints) {
    limits.push_back({to_radians(joint.min_degrees), to_radians(joint.max_degrees)});
  }
  return limits;
}

bool within_limits(const ArmConfig &config, const std::vector<double> &q) {
  for (size_t i = 0; i < q.size(); i++) {
    const double degrees = to_degrees(q[i]);
    if (degrees < config.joints[i].min_degrees - 1e-6 || degrees > config.joints[i].max_degrees + 1e-6) {
      return false;
    }
  }
  return true;
}

// Every arm-joint solution that puts the tip at `tip_arm` with the hand at
// `phi_arm` (both in the arm's own frame) and respects the joints' travel.
// Three joints: the closed form, both elbow branches. Any other count:
// the numerical solver, started from each seed.
std::vector<std::vector<double>> arm_solutions(const ArmConfig &config, const ArmModel &arm,
                                               const Eigen::Vector2d &tip_arm, double phi_arm,
                                               const std::vector<std::vector<double>> &seeds) {
  std::vector<std::vector<double>> solutions;
  if (config.joints.size() == 3) {
    const std::vector<double> offsets = {config.joints[0].dh.theta, config.joints[1].dh.theta,
                                         config.joints[2].dh.theta};
    for (const std::vector<double> &q : planar_3r_ik(config.joints[0].dh.a, config.joints[1].dh.a,
                                                     config.joints[2].dh.a, tip_arm, phi_arm, offsets)) {
      if (within_limits(config, q)) {
        solutions.push_back(q);
      }
    }
    return solutions;
  }
  const std::vector<JointLimit> limits = limits_of(config);
  for (const std::vector<double> &seed : seeds) {
    const PlanarIkResult result = solve_planar_ik(arm, seed, tip_arm, &phi_arm, limits, 80);
    if (result.converged) {
      solutions.push_back(result.joint_values);
      break; // one good solution per pose is plenty for a sweep
    }
  }
  return solutions;
}

} // namespace

bool is_planar_revolute(const ArmConfig &config) {
  if (config.joints.empty()) {
    return false;
  }
  for (const JointConfig &joint : config.joints) {
    if (joint.dh.type != JointType::Revolute || std::abs(joint.dh.alpha) > 1e-9 || std::abs(joint.dh.d) > 1e-9) {
      return false;
    }
  }
  return true;
}

PickPlan plan_grasp(const ArmConfig &config, const BodyGeometry &body, const GraspTarget &target,
                    double current_hip_height, const Eigen::Vector3d &gravity) {
  PickPlan plan;
  if (!is_planar_revolute(config)) {
    plan.reason = "picking needs an arm whose joints all turn in one plane";
    return plan;
  }
  const size_t n = config.joints.size();

  // 1. Turn the waist so the object's center lies on the palm side of the
  //    arm's plane, palmar_offset away from it.
  const double plane_offset = body.shoulder_lateral - target.palmar_offset;
  double forward = 0.0;
  const std::optional<double> yaw = yaw_to_place_point_in_plane(target.grip_point, plane_offset, forward);
  if (!yaw.has_value() || forward < body.min_forward_reach) {
    plan.reason = "too close to the body to grasp";
    return plan;
  }
  if (*yaw < to_radians(body.min_yaw_degrees) || *yaw > to_radians(body.max_yaw_degrees)) {
    plan.reason = "behind the robot - outside the waist's turning range";
    return plan;
  }

  const ArmModel arm = to_arm_model(config);
  const std::vector<LinkMass> links = to_link_masses(config);

  // 2. Hand angles (in the world) to try: whatever the caller allows, or
  //    level only for upright objects, or a fan from well down to slightly up.
  std::vector<double> hand_angles = target.hand_angles;
  if (hand_angles.empty()) {
    hand_angles.push_back(0.0);
    if (!target.keep_hand_level) {
      for (int degrees = -80; degrees <= 30; degrees += 10) {
        if (degrees != 0) {
          hand_angles.push_back(to_radians(static_cast<double>(degrees)));
        }
      }
    }
  }

  // Seeds for the numerical solver (arms other than 3 joints): the last
  // solution found (neighbouring poses in the sweep are close), straight,
  // and folded like a "Z".
  std::vector<std::vector<double>> seeds(3, std::vector<double>(n, 0.0));
  for (size_t i = 0; i < n; i++) {
    seeds[2][i] = (i == 0) ? -0.6 : (i % 2 == 1 ? 1.0 : -0.8);
  }

  // 3. Sweep lift height x hip bend x hand angle; keep the least-loaded pose.
  //    The closed form is cheap enough for a fine grid; the numerical solver
  //    gets a coarser one.
  const bool closed_form = n == 3;
  const double height_step = closed_form ? 0.02 : 0.05;
  const double bend_step_degrees = closed_form ? 5.0 : 7.5;

  double best_score = std::numeric_limits<double>::infinity();
  PickPlan best_overloaded;
  best_overloaded.peak_load_ratio = std::numeric_limits<double>::infinity();
  size_t overloaded_joint = 0;
  double overloaded_torque = 0.0;
  bool any_reachable = false;

  constexpr double kMinClearance = 0.03; // m, every joint and the tip kept this far above the floor
  for (double hip = body.min_hip_height; hip <= body.max_hip_height + 1e-9; hip += height_step) {
    for (double bend_degrees = 0.0; bend_degrees <= body.max_hip_bend_degrees + 1e-9;
         bend_degrees += bend_step_degrees) {
      const double bend = to_radians(bend_degrees);
      const Eigen::Vector2d shoulder = shoulder_in_plane(body, hip, bend);
      // Leaning forward by `bend` turns the arm's base frame by -bend about
      // the lateral axis, so world -> arm frame is a turn by +bend.
      const Eigen::Rotation2Dd world_to_arm(bend);

      for (const double phi_world : hand_angles) {
        // The arm's end-effector point sits forward_offset behind the
        // object's center, along the hand.
        const Eigen::Vector2d tip_world(forward - target.forward_offset * std::cos(phi_world),
                                        target.grip_point.y() - target.forward_offset * std::sin(phi_world));
        const Eigen::Vector2d tip_arm = world_to_arm * (tip_world - shoulder);
        const double phi_arm = phi_world + bend;

        for (const std::vector<double> &q : arm_solutions(config, arm, tip_arm, phi_arm, seeds)) {
          seeds[0] = q;

          // The same arm seen with gravity's frame: shoulder angle minus the
          // bend (see the header comment). Used for floor clearance and torques.
          std::vector<double> q_world = q;
          q_world[0] -= bend;

          bool clears_floor = true;
          for (const Eigen::Matrix4d &frame : arm.forward_kinematics(q_world)) {
            if (shoulder.y() + frame(1, 3) < kMinClearance) {
              clears_floor = false;
            }
          }
          if (!clears_floor) {
            continue;
          }
          any_reachable = true;

          const Eigen::VectorXd torques = static_joint_torques(arm, q_world, links, target.mass, gravity);
          double ratio = 0.0;
          size_t worst = 0;
          for (size_t i = 0; i < n; i++) {
            const double limit = config.joints[i].torque_limit;
            const double r = limit > 0.0 ? std::abs(torques(static_cast<Eigen::Index>(i))) / limit : 0.0;
            if (r > ratio) {
              ratio = r;
              worst = i;
            }
          }

          PickPlan candidate;
          candidate.pose.yaw = *yaw;
          candidate.pose.hip_height = hip;
          candidate.pose.hip_bend = bend;
          candidate.pose.arm = q;
          candidate.hand_angle = phi_world;
          candidate.peak_load_ratio = ratio;

          if (ratio > kPlanningLoadLimit) {
            if (ratio < best_overloaded.peak_load_ratio) {
              best_overloaded = candidate;
              overloaded_joint = worst;
              overloaded_torque = std::abs(torques(static_cast<Eigen::Index>(worst)));
            }
            continue;
          }

          // Lightest load first; then prefer standing upright, the first
          // (preferred) hand angle, and not moving the lift far.
          const double score = ratio + 0.25 * bend + 0.3 * std::abs(phi_world - hand_angles.front()) +
                               0.15 * std::abs(hip - current_hip_height);
          if (score < best_score) {
            best_score = score;
            plan = candidate;
            plan.ok = true;
          }
        }
      }
    }
  }

  if (plan.ok) {
    return plan;
  }

  if (!any_reachable) {
    plan.reason = "out of reach";
    return plan;
  }

  // Reachable, but every way of reaching it overloads something: report
  // the least-bad pose's worst joint.
  const double limit = config.joints[overloaded_joint].torque_limit;
  char message[200];
  std::snprintf(message, sizeof(message), "too heavy - %s would need %.0f N*m (plans keep it under %.0f, %.0f %% of its %.0f limit)",
                joint_label(config, overloaded_joint).c_str(), overloaded_torque, kPlanningLoadLimit * limit,
                100.0 * kPlanningLoadLimit, limit);
  best_overloaded.ok = false;
  best_overloaded.reason = message;
  return best_overloaded;
}

Eigen::Vector3d grip_point_in_world(const ArmConfig &config, const BodyGeometry &body, const BodyPose &pose,
                                    double palmar_offset, double forward_offset) {
  // The arm seen in gravity's frame (shoulder angle minus the lean, as in
  // plan_grasp): its frames are then directly in the waist's vertical plane,
  // x forward and y up, relative to the shoulder.
  std::vector<double> q_world = pose.arm;
  if (!q_world.empty()) {
    q_world[0] -= pose.hip_bend;
  }
  const Eigen::Matrix4d tip = to_arm_model(config).end_effector_pose(q_world);
  const Eigen::Vector2d along = Eigen::Vector2d(tip(0, 0), tip(1, 0)).normalized(); // the hand's direction
  // The palm faces the body (out of the plane) at no roll, and turns toward
  // the thumb side in the plane - up, for a level hand - as the hand rolls.
  const Eigen::Vector2d thumb_side(-along.y(), along.x());
  const Eigen::Vector2d in_plane = shoulder_in_plane(body, pose.hip_height, pose.hip_bend) +
                                   Eigen::Vector2d(tip(0, 3), tip(1, 3)) + forward_offset * along +
                                   palmar_offset * std::sin(pose.hand_roll) * thumb_side;

  // Out of the plane, then turned by the waist (as yaw_to_place_point_in_plane).
  const double lateral = body.shoulder_lateral - palmar_offset * std::cos(pose.hand_roll);
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  return {in_plane.x() * c + lateral * s, in_plane.y(), -in_plane.x() * s + lateral * c};
}

PickPlan plan_reach(const ArmConfig &config, const BodyGeometry &body, const Eigen::Vector3d &point,
                    const BodyPose &current, const double *hand_angle) {
  PickPlan plan;
  plan.pose = current;
  if (!is_planar_revolute(config) || current.arm.size() != config.joints.size()) {
    plan.reason = "needs an arm whose joints all turn in one plane";
    return plan;
  }

  // Turn the waist so the point lies in the arm's plane.
  double forward = 0.0;
  const std::optional<double> yaw = yaw_to_place_point_in_plane(point, body.shoulder_lateral, forward);
  if (!yaw.has_value()) {
    plan.reason = "too close to the body";
    return plan;
  }
  const double clamped_yaw =
      std::clamp(*yaw, to_radians(body.min_yaw_degrees), to_radians(body.max_yaw_degrees));
  if (clamped_yaw != *yaw) {
    plan.reason = "behind the robot - outside the waist's turning range";
    return plan;
  }

  const ArmModel arm = to_arm_model(config);
  const std::vector<JointLimit> limits = limits_of(config);
  constexpr double kMinClearance = 0.03;
  constexpr double kReached = 1e-3; // m

  struct Candidate {
    BodyPose pose;
    double error = std::numeric_limits<double>::infinity();
    double cost = std::numeric_limits<double>::infinity();
  };

  auto solve_at = [&](double hip, double bend) {
    Candidate candidate;
    candidate.pose = current; // what isn't planned here (the hand's roll) stays as it was
    const Eigen::Vector2d shoulder = shoulder_in_plane(body, hip, bend);
    const Eigen::Vector2d tip_arm = Eigen::Rotation2Dd(bend) * (Eigen::Vector2d(forward, point.y()) - shoulder);
    PlanarIkResult result;
    if (hand_angle != nullptr) {
      // World -> arm frame is a turn by +bend (see plan_grasp).
      const double phi_arm = *hand_angle + bend;
      result = solve_planar_ik(arm, current.arm, tip_arm, &phi_arm, limits, 60);
      if (result.position_error > kReached) {
        // The wrist can't point that way there: reach the point anyway,
        // starting from the closest try so the hand stays as near the
        // asked-for direction as the joints allow.
        result = solve_planar_ik(arm, result.joint_values, tip_arm, nullptr, limits, 60);
      }
    } else {
      result = solve_planar_ik(arm, current.arm, tip_arm, nullptr, limits, 60);
    }

    std::vector<double> q_world = result.joint_values;
    q_world[0] -= bend;
    for (const Eigen::Matrix4d &frame : arm.forward_kinematics(q_world)) {
      if (shoulder.y() + frame(1, 3) < kMinClearance) {
        return candidate; // through the floor - not a candidate at all
      }
    }

    candidate.pose.yaw = *yaw;
    candidate.pose.hip_height = hip;
    candidate.pose.hip_bend = bend;
    candidate.pose.arm = result.joint_values;
    candidate.error = result.position_error;
    candidate.cost = 0.5 * std::abs(normalize_angle(*yaw - current.yaw)) + 3.0 * std::abs(hip - current.hip_height) +
                     1.0 * std::abs(bend - current.hip_bend);
    for (size_t i = 0; i < current.arm.size(); i++) {
      candidate.cost += std::abs(result.joint_values[i] - current.arm[i]);
    }
    return candidate;
  };

  constexpr double kOutOfReachCostWeight = 0.03; // m of shortfall per unit of posture change
  // 1. Common case: the arm alone (plus the waist) can follow.
  Candidate best = solve_at(current.hip_height, current.hip_bend);
  if (best.error > kReached) {
    // 2. Bring the lift and the hip lean in, preferring small changes.
    for (double hip = body.min_hip_height; hip <= body.max_hip_height + 1e-9; hip += 0.05) {
      for (double bend_degrees = 0.0; bend_degrees <= body.max_hip_bend_degrees + 1e-9; bend_degrees += 7.5) {
        const Candidate candidate = solve_at(hip, to_radians(bend_degrees));
        const bool reached = candidate.error <= kReached;
        const bool best_reached = best.error <= kReached;
        // Out of reach, "closest" alone flips between very different
        // postures as the target creeps along (many of them stop about
        // equally short), so how far the body has to move counts too.
        const auto shortfall = [](const Candidate &c) { return c.error + kOutOfReachCostWeight * c.cost; };
        if ((reached && (!best_reached || candidate.cost < best.cost)) ||
            (!reached && !best_reached && shortfall(candidate) < shortfall(best))) {
          best = candidate;
        }
      }
    }
  }

  if (!std::isfinite(best.error)) {
    plan.reason = "out of reach";
    return plan;
  }
  plan.pose = best.pose;
  plan.ok = best.error <= kReached;
  if (!plan.ok) {
    plan.reason = "out of reach";
  }
  return plan;
}

PickPlan plan_arm_reach(const ArmConfig &config, const BodyGeometry &body, const Eigen::Vector3d &point,
                        const BodyPose &current, const double *hand_angle) {
  PickPlan plan;
  plan.pose = current;
  if (!is_planar_revolute(config) || current.arm.size() != config.joints.size()) {
    plan.reason = "needs an arm whose joints all turn in one plane";
    return plan;
  }
  // The point in the torso's frame: how far in front of the waist axis
  // (the arm's plane is the torso's x-y plane, shifted sideways).
  const double forward = point.x() * std::cos(current.yaw) - point.z() * std::sin(current.yaw);
  const ArmModel arm = to_arm_model(config);
  const std::vector<JointLimit> limits = limits_of(config);
  constexpr double kMinClearance = 0.03;
  constexpr double kReached = 1e-3; // m

  const Eigen::Vector2d shoulder = shoulder_in_plane(body, current.hip_height, current.hip_bend);
  const Eigen::Vector2d tip_arm =
      Eigen::Rotation2Dd(current.hip_bend) * (Eigen::Vector2d(forward, point.y()) - shoulder);
  PlanarIkResult result;
  if (hand_angle != nullptr) {
    const double phi_arm = *hand_angle + current.hip_bend;
    result = solve_planar_ik(arm, current.arm, tip_arm, &phi_arm, limits, 60);
    if (result.position_error > kReached) {
      result = solve_planar_ik(arm, result.joint_values, tip_arm, nullptr, limits, 60);
    }
  } else {
    result = solve_planar_ik(arm, current.arm, tip_arm, nullptr, limits, 60);
  }
  std::vector<double> q_world = result.joint_values;
  q_world[0] -= current.hip_bend;
  for (const Eigen::Matrix4d &frame : arm.forward_kinematics(q_world)) {
    if (shoulder.y() + frame(1, 3) < kMinClearance) {
      plan.reason = "the arm would go through the floor";
      return plan; // the arm stays as it was
    }
  }
  plan.pose.arm = result.joint_values;
  plan.ok = result.position_error <= kReached;
  if (!plan.ok) {
    plan.reason = "out of reach";
  }
  return plan;
}

Eigen::Vector3d mirrored(const Eigen::Vector3d &point) { return Eigen::Vector3d(point.x(), point.y(), -point.z()); }

BodyPose mirrored(const BodyPose &pose) {
  BodyPose mirror = pose;
  mirror.yaw = -pose.yaw;
  return mirror;
}

} // namespace robotarm
