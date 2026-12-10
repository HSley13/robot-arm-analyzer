// Verifies paths that aren't straight lines in joint space: a linear move
// of the gripper keeps its point on the line (where a joint move between
// the same poses bows away), its derivatives are the ones its poses
// imply, it refuses what it can't reach, and its time-optimal timing
// keeps the torque and motion limits all the way along, curvature and all.
#include <cmath>
#include <string>

#include <gtest/gtest.h>

#include "robotarm/arm_config.hpp"
#include "robotarm/move_path.hpp"
#include "robotarm/units.hpp"

using robotarm::ArmConfig;
using robotarm::BodyGeometry;
using robotarm::BodyPose;
using robotarm::MovePath;
using robotarm::PathPoint;

namespace {

constexpr double kReach = 0.075; // the warehouse gripper's fingers past the flange
constexpr double kDown = -robotarm::kPi / 2.0;

ArmConfig warehouse_arm() {
  return robotarm::to_warehouse_arm(
      robotarm::load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json"));
}

// The gripper pointing straight down over a point in front of the robot.
BodyPose over(const ArmConfig &config, const Eigen::Vector3d &point) {
  robotarm::GraspTarget target;
  target.grip_point = point;
  target.palmar_offset = 0.0;
  target.forward_offset = kReach;
  target.hand_angles = {kDown};
  const robotarm::PickPlan plan = robotarm::plan_grasp(config, BodyGeometry(), target, 0.8);
  EXPECT_TRUE(plan.ok) << plan.reason;
  return plan.pose;
}

Eigen::Vector3d grip(const ArmConfig &config, const BodyPose &pose) {
  return robotarm::grip_point_in_world(config, BodyGeometry(), pose, 0.0, kReach);
}

double distance_to_line(const Eigen::Vector3d &p, const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
  const Eigen::Vector3d along = (b - a).normalized();
  const Eigen::Vector3d off = p - a;
  return (off - off.dot(along) * along).norm();
}

} // namespace

TEST(GripperLine, KeepsTheGripperOnTheLineWhereAJointMoveBowsAway) {
  // From 20 cm above a part straight down to it, the body still.
  const ArmConfig config = warehouse_arm();
  const BodyPose above = over(config, {0.55, 1.20, 0.45});
  const Eigen::Vector3d start = grip(config, above);
  const Eigen::Vector3d target = start - Eigen::Vector3d(0.0, 0.20, 0.0);
  const std::optional<MovePath> line = robotarm::gripper_line_path(config, BodyGeometry(), above, target, kDown, kReach);
  ASSERT_TRUE(line.has_value());

  double off_line = 0.0;
  for (int i = 0; i <= 400; i++) {
    off_line = std::max(off_line, distance_to_line(grip(config, line->at(i / 400.0).pose), start, target));
  }
  EXPECT_LT(off_line, 0.0005); // half a millimetre, between grid points too
  EXPECT_LT((grip(config, line->end()) - target).norm(), 1e-6);
  EXPECT_EQ(line->end().hip_height, above.hip_height); // only the arm moved
  EXPECT_EQ(line->end().yaw, above.yaw);

  // The joint move between the same two poses does not keep to the line.
  const MovePath joint_move = robotarm::straight_path(above, line->end());
  double bow = 0.0;
  for (int i = 0; i <= 400; i++) {
    bow = std::max(bow, distance_to_line(grip(config, joint_move.at(i / 400.0).pose), start, target));
  }
  EXPECT_GT(bow, 10.0 * off_line);
}

TEST(GripperLine, ItsDerivativesAreTheOnesItsPosesImply) {
  const ArmConfig config = warehouse_arm();
  const BodyPose above = over(config, {0.50, 1.10, 0.30});
  const Eigen::Vector3d target = grip(config, above) + Eigen::Vector3d(0.0, -0.15, 0.0);
  const std::optional<MovePath> line = robotarm::gripper_line_path(config, BodyGeometry(), above, target, kDown, kReach);
  ASSERT_TRUE(line.has_value());
  const std::vector<PathPoint> &points = line->points();
  const double ds = line->grid()[1] - line->grid()[0];
  for (size_t k = 1; k + 1 < points.size(); k += 10) {
    for (size_t i = 0; i < 3; i++) {
      const double slope = (points[k + 1].pose.arm[i] - points[k - 1].pose.arm[i]) / (2.0 * ds);
      const double bend =
          (points[k + 1].pose.arm[i] - 2.0 * points[k].pose.arm[i] + points[k - 1].pose.arm[i]) / (ds * ds);
      EXPECT_NEAR(points[k].arm_velocity[i], slope, 1e-3);
      EXPECT_NEAR(points[k].arm_acceleration[i], bend, 1e-2);
    }
  }
  // Not straight in joint space: the joints curve to keep the tool straight.
  EXPECT_GT(std::abs(points[50].arm_acceleration[1]), 1e-3);
}

TEST(GripperLine, RefusesWhatItCantDo) {
  const ArmConfig config = warehouse_arm();
  const BodyPose above = over(config, {0.55, 1.10, 0.45});
  const Eigen::Vector3d start = grip(config, above);
  // Out of the arm's plane: only the waist could get there.
  EXPECT_FALSE(robotarm::gripper_line_path(config, BodyGeometry(), above, start + Eigen::Vector3d(0.0, 0.0, 0.1),
                                           kDown, kReach)
                   .has_value());
  // Further than the arm reaches.
  const Eigen::Vector3d forward(std::cos(above.yaw), 0.0, -std::sin(above.yaw));
  EXPECT_FALSE(
      robotarm::gripper_line_path(config, BodyGeometry(), above, start + 1.0 * forward, kDown, kReach).has_value());
  // Only for three-joint planar arms.
  ArmConfig four = config;
  four.joints.push_back(four.joints.back());
  BodyPose four_pose = above;
  four_pose.arm.push_back(0.0);
  EXPECT_FALSE(robotarm::gripper_line_path(four, BodyGeometry(), four_pose, start, kDown, kReach).has_value());
}

TEST(GripperLine, ItsFastestTimingKeepsEveryLimitAlongTheCurve) {
  // Lowering 4 kg 20 cm: densely, between grid points too, the torques
  // stay under 90 % and every joint within its top speed and acceleration
  // - q'' * sdot^2 included.
  const ArmConfig config = warehouse_arm();
  const BodyPose above = over(config, {0.55, 1.20, 0.45});
  const Eigen::Vector3d target = grip(config, above) - Eigen::Vector3d(0.0, 0.20, 0.0);
  const std::optional<MovePath> line = robotarm::gripper_line_path(config, BodyGeometry(), above, target, kDown, kReach);
  ASSERT_TRUE(line.has_value());
  const robotarm::MotionLimits limits;
  const robotarm::TimedMove move = robotarm::time_optimal_path(config, BodyGeometry(), *line, 4.0,
                                                                 BodyGeometry().shoulder_lateral, limits, 0.9);
  ASSERT_TRUE(move.ok);
  EXPECT_GT(move.timing.duration(), 0.1);

  const robotarm::PathDynamics dynamics(config, BodyGeometry(), *line, 4.0, BodyGeometry().shoulder_lateral);
  for (int i = 0; i <= 2000; i++) {
    const robotarm::PathState state = robotarm::sample(move.timing, move.timing.duration() * i / 2000.0);
    const PathPoint point = line->at(state.s);
    const Eigen::VectorXd tau = dynamics.torques(state.s, state.ds, state.dds);
    for (size_t j = 0; j < 3; j++) {
      EXPECT_LE(std::abs(tau(static_cast<Eigen::Index>(j))), 0.9 * config.joints[j].torque_limit + 0.05);
      EXPECT_LE(std::abs(point.arm_velocity[j] * state.ds), limits.joint_speed * 1.01);
      EXPECT_LE(std::abs(point.arm_velocity[j] * state.dds + point.arm_acceleration[j] * state.ds * state.ds),
                limits.joint_acceleration * 1.05);
    }
  }
}

namespace {

// Each arm joint's acceleration at time t of a timing along a path.
std::vector<double> joint_accelerations(const MovePath &path, const robotarm::PathTiming &timing, double t) {
  const robotarm::PathState state = robotarm::sample(timing, t);
  const PathPoint point = path.at(state.s);
  std::vector<double> result;
  for (size_t j = 0; j < point.arm_velocity.size(); j++) {
    result.push_back(point.arm_velocity[j] * state.dds + point.arm_acceleration[j] * state.ds * state.ds);
  }
  return result;
}

// The largest |change of a joint's acceleration| / second over any 10 ms.
double worst_jerk(const MovePath &path, const robotarm::PathTiming &timing) {
  constexpr double kSpan = 0.01;
  double worst = 0.0;
  for (double t = -kSpan; t < timing.duration() + kSpan; t += 0.001) {
    const std::vector<double> before = joint_accelerations(path, timing, t);
    const std::vector<double> after = joint_accelerations(path, timing, t + kSpan);
    for (size_t j = 0; j < before.size(); j++) {
      worst = std::max(worst, std::abs(after[j] - before[j]) / kSpan);
    }
  }
  return worst;
}

} // namespace

TEST(JerkLimited, RampsWhereTheFastestMoveSwitchesAndKeepsEveryOtherLimit) {
  // The 4 kg lowering above: the fastest timing's accelerations jump
  // (bang-bang); jerk-limited, every joint's ramps within its jerk limit,
  // a little slower, every other limit still kept - curvature and all.
  const ArmConfig config = warehouse_arm();
  const BodyPose above = over(config, {0.55, 1.20, 0.45});
  const Eigen::Vector3d target = grip(config, above) - Eigen::Vector3d(0.0, 0.20, 0.0);
  const std::optional<MovePath> line = robotarm::gripper_line_path(config, BodyGeometry(), above, target, kDown, kReach);
  ASSERT_TRUE(line.has_value());
  const robotarm::MotionLimits limits;
  const double lateral = BodyGeometry().shoulder_lateral;
  const robotarm::TimedMove fast = robotarm::time_optimal_path(config, BodyGeometry(), *line, 4.0, lateral, limits, 0.9);
  const robotarm::TimedMove smooth = robotarm::jerk_limited_path(config, BodyGeometry(), *line, 4.0, lateral, limits, 0.9);
  ASSERT_TRUE(fast.ok);
  ASSERT_TRUE(smooth.ok);

  EXPECT_GT(worst_jerk(*line, fast.timing), 3.0 * limits.joint_jerk);
  EXPECT_LE(worst_jerk(*line, smooth.timing), limits.joint_jerk * 1.03);
  EXPECT_GT(smooth.timing.duration(), fast.timing.duration());
  EXPECT_LT(smooth.timing.duration(), fast.timing.duration() + 0.15);

  const robotarm::PathDynamics dynamics(config, BodyGeometry(), *line, 4.0, lateral);
  for (int i = 0; i <= 2000; i++) {
    const robotarm::PathState state = robotarm::sample(smooth.timing, smooth.timing.duration() * i / 2000.0);
    const PathPoint point = line->at(state.s);
    const Eigen::VectorXd tau = dynamics.torques(state.s, state.ds, state.dds);
    for (size_t j = 0; j < 3; j++) {
      EXPECT_LE(std::abs(tau(static_cast<Eigen::Index>(j))), 0.9 * config.joints[j].torque_limit + 0.05);
      EXPECT_LE(std::abs(point.arm_velocity[j] * state.ds), limits.joint_speed * 1.01);
      EXPECT_LE(std::abs(point.arm_velocity[j] * state.dds + point.arm_acceleration[j] * state.ds * state.ds),
                limits.joint_acceleration * 1.05);
    }
  }
  EXPECT_LE(smooth.loads.peak_load_ratio, 0.9 + 1e-3);
  EXPECT_EQ(robotarm::sample(smooth.timing, smooth.timing.duration()).s, 1.0);
}

TEST(JerkLimited, ATorqueBoundMoveStillKeepsItsTorques) {
  // Lifting 9 kg from low in front to chest height, crouched to standing:
  // the joints' torques, not the motion limits, set the fastest timing's
  // pace (it rides 90 %). Ramped, the accelerations are averages taken a
  // little way along the path from where they were allowed - checked
  // densely here, the torques still keep under 90 %.
  const ArmConfig config = robotarm::load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json");
  BodyPose from;
  from.hip_height = 0.55;
  from.hip_bend = 0.5;
  from.arm = {-0.9, 0.3, 0.2};
  BodyPose to = from;
  to.yaw = 0.4;
  to.hip_height = 0.85;
  to.hip_bend = 0.1;
  to.arm = {-0.2, 1.1, -0.3};
  const double lateral = BodyGeometry().shoulder_lateral;
  const robotarm::MotionLimits limits;
  const robotarm::TimedMove fast =
      robotarm::time_optimal_move(config, BodyGeometry(), from, to, 9.0, lateral, limits, 0.9);
  const robotarm::TimedMove smooth =
      robotarm::jerk_limited_move(config, BodyGeometry(), from, to, 9.0, lateral, limits, 0.9);
  ASSERT_TRUE(fast.ok);
  ASSERT_TRUE(smooth.ok);
  EXPECT_NEAR(fast.loads.peak_load_ratio, 0.9, 1e-6);
  const MovePath path = robotarm::straight_path(from, to);
  EXPECT_LE(worst_jerk(path, smooth.timing), limits.joint_jerk * 1.03);
  const robotarm::MoveLoads loads =
      robotarm::check_move_loads(config, BodyGeometry(), from, to, smooth.timing, 9.0, lateral, false, 4000);
  EXPECT_LE(loads.peak_load_ratio, 0.9 + 2e-3);
  EXPECT_GT(smooth.timing.duration(), fast.timing.duration());
  EXPECT_LT(smooth.timing.duration(), 1.5 * fast.timing.duration());
}

TEST(JerkLimited, WithoutAJerkLimitItIsTheFastestMove) {
  const ArmConfig config = warehouse_arm();
  const BodyPose from = over(config, {0.55, 1.10, 0.45});
  const BodyPose to = over(config, {0.50, 1.00, -0.45});
  robotarm::MotionLimits limits;
  limits.body_jerk = {0.0, 0.0, 0.0};
  limits.joint_jerk = 0.0;
  limits.roll_jerk = 0.0;
  const double lateral = BodyGeometry().shoulder_lateral;
  const robotarm::TimedMove fast = robotarm::time_optimal_move(config, BodyGeometry(), from, to, 2.0, lateral, limits, 0.9);
  const robotarm::TimedMove same = robotarm::jerk_limited_move(config, BodyGeometry(), from, to, 2.0, lateral, limits, 0.9);
  EXPECT_EQ(same.timing.times, fast.timing.times);
}
