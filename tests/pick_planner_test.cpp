#include <cmath>
#include <string>

#include <gtest/gtest.h>

#include "robotarm/arm_config.hpp"
#include "robotarm/arm_model.hpp"
#include "robotarm/pick_planner.hpp"
#include "robotarm/units.hpp"

using robotarm::ArmConfig;
using robotarm::ArmModel;
using robotarm::BodyGeometry;
using robotarm::GraspTarget;
using robotarm::PickPlan;
using robotarm::kPi;

namespace {

ArmConfig humanoid_arm() {
  return robotarm::load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json");
}

// Where the hand's grip center actually ends up for a plan: forward
// kinematics in the arm plane, then the plane placed in the world by the
// body pose - the same chain of transforms the 3D view applies.
Eigen::Vector3d grip_point_of(const ArmConfig &config, const BodyGeometry &body, const PickPlan &plan,
                              const GraspTarget &target) {
  const ArmModel arm = robotarm::to_arm_model(config);
  const Eigen::Matrix4d tip = arm.forward_kinematics(plan.pose.arm).back();
  // Arm frame -> the (unturned) body plane: rotate by -bend, then offset
  // by the shoulder's position.
  const Eigen::Vector2d tip_plane = Eigen::Rotation2Dd(-plan.pose.hip_bend) * Eigen::Vector2d(tip(0, 3), tip(1, 3)) +
                                    robotarm::shoulder_in_plane(body, plan.pose.hip_height, plan.pose.hip_bend);
  const double phi = plan.hand_angle;
  // In the torso frame: x forward, y up, z to the right; the object center
  // is forward_offset along the hand and palmar_offset toward -z from the
  // arm's plane.
  const Eigen::Vector3d local(tip_plane.x() + target.forward_offset * std::cos(phi),
                              tip_plane.y() + target.forward_offset * std::sin(phi),
                              body.shoulder_lateral - target.palmar_offset);
  const double c = std::cos(plan.pose.yaw);
  const double s = std::sin(plan.pose.yaw);
  return {local.x() * c + local.z() * s, local.y(), -local.x() * s + local.z() * c};
}

} // namespace

TEST(PlanarIk, BothElbowSolutionsReachTheTargetWithTheRequestedHandAngle) {
  const ArmModel arm({robotarm::DHParameter(0.30), robotarm::DHParameter(0.27), robotarm::DHParameter(0.095)});
  const Eigen::Vector2d target(0.35, -0.25);
  const double phi = robotarm::to_radians(-20.0);

  const auto solutions = robotarm::planar_3r_ik(0.30, 0.27, 0.095, target, phi);
  ASSERT_EQ(solutions.size(), 2u);
  for (const auto &q : solutions) {
    const Eigen::Matrix4d tip = arm.forward_kinematics(q).back();
    EXPECT_NEAR(tip(0, 3), target.x(), 1e-9);
    EXPECT_NEAR(tip(1, 3), target.y(), 1e-9);
    EXPECT_NEAR(q[0] + q[1] + q[2], phi, 1e-9); // planar: the hand's angle is the sum
  }
  // The two solutions bend the elbow opposite ways.
  EXPECT_LT(solutions[0][1] * solutions[1][1], 0.0);
}

TEST(PlanarIk, NoSolutionBeyondReach) {
  EXPECT_TRUE(robotarm::planar_3r_ik(0.30, 0.27, 0.095, Eigen::Vector2d(0.9, 0.0), 0.0).empty());
}

TEST(PlanarIk, ThetaOffsetsAreSubtractedOut) {
  const std::vector<double> offsets = {0.1, -0.2, 0.3};
  const auto plain = robotarm::planar_3r_ik(0.3, 0.27, 0.095, Eigen::Vector2d(0.3, 0.1), 0.2);
  const auto shifted = robotarm::planar_3r_ik(0.3, 0.27, 0.095, Eigen::Vector2d(0.3, 0.1), 0.2, offsets);
  ASSERT_EQ(plain.size(), shifted.size());
  for (size_t i = 0; i < 3; i++) {
    EXPECT_NEAR(shifted[0][i], plain[0][i] - offsets[i], 1e-9);
  }
}

TEST(WaistYaw, PutsThePointAtTheRequestedPlaneOffset) {
  for (const Eigen::Vector3d point : {Eigen::Vector3d(0.5, 0, 0.0), Eigen::Vector3d(0.1, 0, 0.6),
                                      Eigen::Vector3d(-0.3, 0, -0.4), Eigen::Vector3d(0.4, 0, -0.2)}) {
    double forward = 0.0;
    const auto yaw = robotarm::yaw_to_place_point_in_plane(point, 0.16, forward);
    ASSERT_TRUE(yaw.has_value());
    // Back into the torso frame: rotate the world point by -yaw.
    const double c = std::cos(*yaw);
    const double s = std::sin(*yaw);
    const double local_x = point.x() * c - point.z() * s;
    const double local_z = point.x() * s + point.z() * c;
    EXPECT_NEAR(local_x, forward, 1e-9);
    EXPECT_NEAR(local_z, 0.16, 1e-9);
  }
}

TEST(WaistYaw, NoAnswerInsideTheBody) {
  double forward = 0.0;
  EXPECT_FALSE(robotarm::yaw_to_place_point_in_plane(Eigen::Vector3d(0.05, 0, 0.05), 0.16, forward).has_value());
}

TEST(PickPlanner, GraspsABottleOnTheFloorByCrouchingAndBending) {
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  GraspTarget bottle;
  bottle.grip_point = Eigen::Vector3d(0.55, 0.09, 0.25);
  bottle.palmar_offset = 0.06;
  bottle.forward_offset = 0.007;
  bottle.mass = 1.0;

  const PickPlan plan = robotarm::plan_grasp(config, body, bottle, 0.8);
  ASSERT_TRUE(plan.ok) << plan.reason;
  // Had to get the shoulder down near the floor: lower the lift, lean in.
  EXPECT_LT(robotarm::shoulder_in_plane(body, plan.pose.hip_height, plan.pose.hip_bend).y(), 0.9);
  EXPECT_GT(plan.pose.hip_bend, 0.0);
  EXPECT_NEAR(plan.hand_angle, 0.0, 1e-12);   // upright object -> level hand
  EXPECT_LT(plan.peak_load_ratio, 1.0);
  EXPECT_LT((grip_point_of(config, body, plan, bottle) - bottle.grip_point).norm(), 1e-6);

  // Every joint within its travel.
  for (size_t i = 0; i < 3; i++) {
    const double degrees = robotarm::to_degrees(plan.pose.arm[i]);
    EXPECT_GE(degrees, config.joints[i].min_degrees - 1e-6);
    EXPECT_LE(degrees, config.joints[i].max_degrees + 1e-6);
  }
}

TEST(PickPlanner, TurnsTheWaistTowardAnObjectToTheSide) {
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  GraspTarget target;
  target.grip_point = Eigen::Vector3d(0.05, 0.85, 0.60); // off to the robot's right, table height
  target.palmar_offset = 0.06;
  target.mass = 0.5;

  const PickPlan plan = robotarm::plan_grasp(config, body, target, 0.8);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_LT(plan.pose.yaw, -0.5); // turned right (negative yaw about +Y)
  EXPECT_LT((grip_point_of(config, body, plan, target) - target.grip_point).norm(), 1e-6);
}

TEST(PickPlanner, ReportsOutOfReach) {
  GraspTarget far;
  far.grip_point = Eigen::Vector3d(1.8, 0.5, 0.2);
  const PickPlan plan = robotarm::plan_grasp(humanoid_arm(), BodyGeometry(), far, 0.8);
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(plan.reason, "out of reach");
}

TEST(PickPlanner, ReportsTooCloseToTheBody) {
  GraspTarget near;
  near.grip_point = Eigen::Vector3d(0.05, 0.8, 0.10);
  const PickPlan plan = robotarm::plan_grasp(humanoid_arm(), BodyGeometry(), near, 0.8);
  EXPECT_FALSE(plan.ok);
  EXPECT_NE(plan.reason.find("too close"), std::string::npos);
}

TEST(PickPlanner, RefusesAnObjectTooHeavyForTheJointsAndSaysWhichJoint) {
  GraspTarget heavy;
  heavy.grip_point = Eigen::Vector3d(0.55, 0.10, 0.2);
  heavy.palmar_offset = 0.04;
  heavy.mass = 60.0;
  const PickPlan plan = robotarm::plan_grasp(humanoid_arm(), BodyGeometry(), heavy, 0.8);
  EXPECT_FALSE(plan.ok);
  EXPECT_NE(plan.reason.find("too heavy"), std::string::npos) << plan.reason;
  EXPECT_GT(plan.peak_load_ratio, robotarm::kPlanningLoadLimit);
}

TEST(PickPlanner, KeepsAMarginBelowEveryJointsLimit) {
  // Heavy enough that the lightest-loaded way to hold it uses more than
  // 80 % but less than 100 % of some joint: refused, though no joint would
  // be past its limit standing still - there'd be nothing left for moving.
  GraspTarget target;
  target.grip_point = Eigen::Vector3d(0.55, 0.10, 0.2);
  target.palmar_offset = 0.04;
  double lightest_refused = 0.0;
  for (double mass = 1.0; mass < 60.0; mass += 0.5) {
    target.mass = mass;
    const PickPlan plan = robotarm::plan_grasp(humanoid_arm(), BodyGeometry(), target, 0.8);
    if (!plan.ok) {
      lightest_refused = mass;
      EXPECT_GT(plan.peak_load_ratio, robotarm::kPlanningLoadLimit);
      EXPECT_LT(plan.peak_load_ratio, 1.0) << "refused only once something is overloaded at " << mass << " kg";
      EXPECT_NE(plan.reason.find("80 %"), std::string::npos) << plan.reason;
      break;
    }
    EXPECT_LE(plan.peak_load_ratio, robotarm::kPlanningLoadLimit + 1e-12);
  }
  EXPECT_GT(lightest_refused, 0.0);
}

TEST(PickPlanner, MayTiltTheHandForObjectsThatDontNeedToStayUpright) {
  // High and close in (a top shelf right in front of the face): a level
  // hand can't fold in there within the joints' travel, a tilted one can.
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  GraspTarget ball;
  ball.grip_point = Eigen::Vector3d(0.34, 1.50, 0.25);
  ball.palmar_offset = 0.075;
  ball.mass = 0.4;

  ball.keep_hand_level = true;
  const PickPlan level = robotarm::plan_grasp(config, body, ball, 0.8);
  ball.keep_hand_level = false;
  const PickPlan tilted = robotarm::plan_grasp(config, body, ball, 0.8);

  EXPECT_FALSE(level.ok);
  ASSERT_TRUE(tilted.ok) << tilted.reason;
  EXPECT_NE(tilted.hand_angle, 0.0);
  EXPECT_LT((grip_point_of(config, body, tilted, ball) - ball.grip_point).norm(), 1e-6);
}

TEST(PickPlanner, RejectsArmsItCantPlanFor) {
  ArmConfig config = humanoid_arm();
  config.joints[1].dh.alpha = 1.0; // out of plane
  const PickPlan plan = robotarm::plan_grasp(config, BodyGeometry(), GraspTarget(), 1.0);
  EXPECT_FALSE(plan.ok);
}

namespace {
// A five-joint warehouse-style arm with wide joint travel.
ArmConfig five_joint_arm() {
  ArmConfig config = humanoid_arm();
  config.joints.clear();
  const double lengths[] = {0.22, 0.20, 0.16, 0.12, 0.08};
  for (const double a : lengths) {
    robotarm::JointConfig joint;
    joint.dh = robotarm::DHParameter(a);
    joint.min_degrees = -170.0;
    joint.max_degrees = 170.0;
    joint.mass = 0.8;
    joint.torque_limit = 80.0;
    config.joints.push_back(joint);
  }
  return config;
}
} // namespace

TEST(PickPlanner, PlansForArmsWithMoreJointsToo) {
  const ArmConfig config = five_joint_arm();
  const BodyGeometry body;
  GraspTarget box;
  box.grip_point = Eigen::Vector3d(0.60, 0.20, 0.20);
  box.palmar_offset = 0.0;
  box.forward_offset = 0.06;
  box.mass = 1.0;
  box.hand_angles = {-kPi / 2.0}; // gripper straight down, from above

  const PickPlan plan = robotarm::plan_grasp(config, body, box, 0.8);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(plan.pose.arm.size(), 5u);
  EXPECT_NEAR(plan.hand_angle, -kPi / 2.0, 1e-12);
  EXPECT_LT((grip_point_of(config, body, plan, box) - box.grip_point).norm(), 1e-3);
}

TEST(PickPlanner, ExplicitHandAnglesOverrideTheLevelRule) {
  GraspTarget can;
  can.grip_point = Eigen::Vector3d(0.55, 0.20, 0.25);
  can.palmar_offset = 0.04;
  can.mass = 0.3;
  can.keep_hand_level = true;
  can.hand_angles = {-kPi / 4.0};
  const PickPlan plan = robotarm::plan_grasp(humanoid_arm(), BodyGeometry(), can, 0.8);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_NEAR(plan.hand_angle, -kPi / 4.0, 1e-12);
}

namespace {
robotarm::BodyPose standing_pose() {
  robotarm::BodyPose pose;
  pose.yaw = 0.0;
  pose.hip_height = 0.8;
  pose.hip_bend = 0.0;
  pose.arm = {robotarm::to_radians(-70.0), robotarm::to_radians(65.0), robotarm::to_radians(5.0)};
  return pose;
}

Eigen::Vector3d tip_point_of(const ArmConfig &config, const BodyGeometry &body, const robotarm::BodyPose &pose) {
  const ArmModel arm = robotarm::to_arm_model(config);
  const Eigen::Matrix4d tip = arm.forward_kinematics(pose.arm).back();
  const Eigen::Vector2d plane = Eigen::Rotation2Dd(-pose.hip_bend) * Eigen::Vector2d(tip(0, 3), tip(1, 3)) +
                                robotarm::shoulder_in_plane(body, pose.hip_height, pose.hip_bend);
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  return {plane.x() * c + body.shoulder_lateral * s, plane.y(), -plane.x() * s + body.shoulder_lateral * c};
}
} // namespace

TEST(ReachPlanner, FollowsANearbyPointWithTheArmAlone) {
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  const robotarm::BodyPose start = standing_pose();
  const Eigen::Vector3d point(0.40, 1.05, 0.30);
  const PickPlan plan = robotarm::plan_reach(config, body, point, start);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_DOUBLE_EQ(plan.pose.hip_height, start.hip_height); // body didn't have to move
  EXPECT_DOUBLE_EQ(plan.pose.hip_bend, start.hip_bend);
  EXPECT_LT((tip_point_of(config, body, plan.pose) - point).norm(), 1e-3);
}

TEST(ReachPlanner, CrouchesAndLeansForAPointNearTheFloor) {
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  const Eigen::Vector3d point(0.55, 0.10, -0.20);
  const PickPlan plan = robotarm::plan_reach(config, body, point, standing_pose());
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_LT((tip_point_of(config, body, plan.pose) - point).norm(), 1e-3);
}

TEST(ReachPlanner, StopsShortButStillGivesAPoseWhenOutOfReach) {
  const ArmConfig config = humanoid_arm();
  const PickPlan plan = robotarm::plan_reach(config, BodyGeometry(), Eigen::Vector3d(2.5, 1.0, 0.0), standing_pose());
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(plan.pose.arm.size(), 3u);
}

TEST(ReachPlanner, OutOfReachPosturesDontFlipAsTheTargetCreeps) {
  // Dragging the hand beyond reach: each small step of the target should
  // only nudge the pose, never swap to a different way of leaning.
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  robotarm::BodyPose pose = standing_pose();
  for (int i = 0; i < 20; i++) {
    const Eigen::Vector3d point(1.3 + 0.01 * i, 0.4 + 0.01 * i, 0.2);
    const PickPlan plan = robotarm::plan_reach(config, body, point, pose);
    ASSERT_FALSE(plan.ok);
    if (i > 0) {
      EXPECT_LT(std::abs(plan.pose.hip_height - pose.hip_height), 0.11) << "step " << i;
      EXPECT_LT(std::abs(plan.pose.hip_bend - pose.hip_bend), robotarm::to_radians(16.0)) << "step " << i;
    }
    pose = plan.pose;
  }
}

TEST(ReachPlanner, PointsTheHandTheWayItIsAsked) {
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  const Eigen::Vector3d point(0.40, 1.05, 0.30);
  for (const double degrees : {-30.0, 0.0, 25.0}) {
    const double angle = robotarm::to_radians(degrees);
    const PickPlan plan = robotarm::plan_reach(config, body, point, standing_pose(), &angle);
    ASSERT_TRUE(plan.ok) << plan.reason;
    EXPECT_LT((tip_point_of(config, body, plan.pose) - point).norm(), 1e-3);
    // The hand's direction in the world: the joint angles' sum, less the lean.
    const double hand = plan.pose.arm[0] + plan.pose.arm[1] + plan.pose.arm[2] - plan.pose.hip_bend;
    EXPECT_NEAR(hand, angle, robotarm::to_radians(1.0)) << degrees << " deg";
  }
}

TEST(ReachPlanner, ReachesThePointEvenWhenTheWristCantPointThatWay) {
  // Straight up is far past the wrist's travel at this point: the hand
  // still gets there, just not pointing straight up.
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  const Eigen::Vector3d point(0.55, 1.00, 0.25);
  const double up = robotarm::to_radians(90.0);
  const PickPlan plan = robotarm::plan_reach(config, body, point, standing_pose(), &up);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_LT((tip_point_of(config, body, plan.pose) - point).norm(), 1e-3);
}

TEST(ReachPlanner, WorksForAFiveJointArm) {
  const ArmConfig config = five_joint_arm();
  robotarm::BodyPose start = standing_pose();
  start.arm = {-0.6, 1.0, -0.8, 0.6, 0.2};
  const Eigen::Vector3d point(0.50, 0.90, -0.30);
  const PickPlan plan = robotarm::plan_reach(config, BodyGeometry(), point, start);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_LT((tip_point_of(config, BodyGeometry(), plan.pose) - point).norm(), 1e-3);
}

// grip_point_in_world is plan_grasp run forward: the planned pose must put
// the grip center exactly where the plan was asked to put it.
TEST(GripPoint, IsWherePlanGraspPutsTheObject) {
  struct Case {
    ArmConfig config;
    Eigen::Vector3d point;
    double palmar;
    double forward;
  };
  const std::vector<Case> cases = {
      {humanoid_arm(), {0.62, 0.10, 0.30}, 0.05, 0.004},  // low, beside the robot: crouch + lean
      {humanoid_arm(), {0.45, 0.80, -0.40}, 0.05, 0.004}, // table height, waist turned the other way
      {five_joint_arm(), {0.55, 0.40, 0.35}, 0.0, 0.075}, // a warehouse arm with a gripper
  };
  for (const Case &c : cases) {
    GraspTarget target;
    target.grip_point = c.point;
    target.palmar_offset = c.palmar;
    target.forward_offset = c.forward;
    target.keep_hand_level = true;
    const PickPlan plan = robotarm::plan_grasp(c.config, BodyGeometry(), target, 0.8);
    ASSERT_TRUE(plan.ok) << plan.reason;
    const Eigen::Vector3d grip =
        robotarm::grip_point_in_world(c.config, BodyGeometry(), plan.pose, c.palmar, c.forward);
    EXPECT_LT((grip - c.point).norm(), 2e-3) << "got " << grip.transpose() << ", wanted " << c.point.transpose();
  }
}

TEST(GripPoint, TurnsWithTheHandsRoll) {
  // A level hand straight ahead (waist at 0): rolled palm-up, what's in the
  // hand sits above it instead of beside it, toward the body.
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  robotarm::BodyPose pose = standing_pose();
  pose.arm = {robotarm::to_radians(-30.0), robotarm::to_radians(30.0), 0.0}; // hand level
  const Eigen::Vector3d palm_in = robotarm::grip_point_in_world(config, body, pose, 0.05, 0.0);
  pose.hand_roll = robotarm::kPi / 2.0;
  const Eigen::Vector3d palm_up = robotarm::grip_point_in_world(config, body, pose, 0.05, 0.0);
  const Eigen::Vector3d at_hand = robotarm::grip_point_in_world(config, body, pose, 0.0, 0.0);
  EXPECT_NEAR(palm_up.y() - at_hand.y(), 0.05, 1e-9);           // above the hand
  EXPECT_NEAR(palm_up.z(), at_hand.z(), 1e-9);                   // not beside it
  EXPECT_NEAR(at_hand.z() - palm_in.z(), 0.05, 1e-9);            // unrolled: toward the body (-z)
}

TEST(ReachPlanner, LeavesTheHandsRollAsItWas) {
  robotarm::BodyPose start = standing_pose();
  start.hand_roll = 0.7;
  const PickPlan plan = robotarm::plan_reach(humanoid_arm(), BodyGeometry(), Eigen::Vector3d(0.40, 1.05, 0.30), start);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_DOUBLE_EQ(plan.pose.hand_roll, 0.7);
}

TEST(ArmReach, MovesTheArmAloneTheBodyStaysPut) {
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  robotarm::BodyPose start = standing_pose();
  start.yaw = 0.3;
  start.hand_roll = 0.5;
  // A point in the arm's plane: the tip of some other arm pose there.
  robotarm::BodyPose other = start;
  other.arm = {robotarm::to_radians(-40.0), robotarm::to_radians(50.0), robotarm::to_radians(0.0)};
  const Eigen::Vector3d point = tip_point_of(config, body, other);
  const PickPlan plan = robotarm::plan_arm_reach(config, body, point, start);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_DOUBLE_EQ(plan.pose.yaw, start.yaw);
  EXPECT_DOUBLE_EQ(plan.pose.hip_height, start.hip_height);
  EXPECT_DOUBLE_EQ(plan.pose.hip_bend, start.hip_bend);
  EXPECT_DOUBLE_EQ(plan.pose.hand_roll, start.hand_roll);
  EXPECT_LT((tip_point_of(config, body, plan.pose) - point).norm(), 1e-3);
}

TEST(ArmReach, ASidewaysPointIsReachedInTheArmsPlane) {
  // 25 cm to the side of the arm's plane: the waist would have to turn, so
  // the hand gets the in-plane part (same forward distance and height).
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  const robotarm::BodyPose start = standing_pose();
  const PickPlan plan = robotarm::plan_arm_reach(config, body, Eigen::Vector3d(0.40, 1.05, 0.20 - 0.25), start);
  ASSERT_TRUE(plan.ok) << plan.reason;
  const Eigen::Vector3d tip = tip_point_of(config, body, plan.pose);
  EXPECT_NEAR(tip.x(), 0.40, 1e-3);
  EXPECT_NEAR(tip.y(), 1.05, 1e-3);
  EXPECT_NEAR(tip.z(), 0.20, 1e-9);
}

TEST(ArmReach, NeverThroughTheFloor) {
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  const robotarm::BodyPose start = standing_pose();
  const PickPlan plan = robotarm::plan_arm_reach(config, body, Eigen::Vector3d(0.30, -0.5, 0.20), start);
  EXPECT_FALSE(plan.ok);
  EXPECT_GT(tip_point_of(config, body, plan.pose).y(), 0.0);
}

TEST(Mirror, TheLeftArmIsTheRightArmOfTheMirroredRobot) {
  // Plan the left hand to a point by planning the right one to its mirror
  // image: the mirrored answer puts the left grip point there.
  const ArmConfig config = humanoid_arm();
  const BodyGeometry body;
  robotarm::BodyPose start = standing_pose();
  start.yaw = 0.4;
  const Eigen::Vector3d left_target(0.45, 1.0, -0.35);
  const PickPlan plan = robotarm::plan_reach(config, body, robotarm::mirrored(left_target), robotarm::mirrored(start));
  ASSERT_TRUE(plan.ok) << plan.reason;
  const robotarm::BodyPose left = robotarm::mirrored(plan.pose);
  const Eigen::Vector3d left_tip =
      robotarm::mirrored(robotarm::grip_point_in_world(config, body, robotarm::mirrored(left), 0.0, 0.0));
  EXPECT_LT((left_tip - left_target).norm(), 1e-3);
  // Mirroring twice changes nothing.
  EXPECT_DOUBLE_EQ(robotarm::mirrored(robotarm::mirrored(start)).yaw, start.yaw);
  EXPECT_EQ(robotarm::mirrored(robotarm::mirrored(left_target)), left_target);
  // The left shoulder is on the robot's left: -z at yaw 0.
  robotarm::BodyPose ahead = standing_pose();
  ahead.arm = {0.0, 0.0, 0.0}; // straight forward
  EXPECT_LT(robotarm::mirrored(robotarm::grip_point_in_world(config, body, robotarm::mirrored(ahead), 0.0, 0.0)).z(),
            0.0);
}

TEST(ShoulderMotion, MatchesTheShoulderTrajectoryDifferentiatedNumerically) {
  // Waist, lift and lean all moving at once (smooth made-up curves): the
  // shoulder's world position and the arm frame's orientation, differenced
  // numerically, must give what shoulder_motion() computes in closed form.
  const BodyGeometry body;
  const double lateral = body.shoulder_lateral;
  auto yaw = [](double t) { return 0.3 + 0.8 * t + 0.5 * t * t; };
  auto hip = [](double t) { return 0.7 + 0.2 * t - 0.6 * t * t; };
  auto bend = [](double t) { return 0.4 + 0.9 * t + 0.7 * t * t; };
  auto arm_frame = [&](double t) -> Eigen::Matrix3d {
    return (Eigen::AngleAxisd(yaw(t), Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(-bend(t), Eigen::Vector3d::UnitZ()))
        .toRotationMatrix();
  };
  auto shoulder = [&](double t) -> Eigen::Vector3d {
    const Eigen::Vector3d in_torso(body.hip_to_shoulder * std::sin(bend(t)),
                                   hip(t) + body.hip_to_shoulder * std::cos(bend(t)), lateral);
    return Eigen::AngleAxisd(yaw(t), Eigen::Vector3d::UnitY()) * in_torso;
  };
  auto omega_in_arm = [&](double t, double h) -> Eigen::Vector3d {
    const Eigen::Matrix3d skew = arm_frame(t).transpose() * (arm_frame(t + h) - arm_frame(t - h)) / (2.0 * h);
    return Eigen::Vector3d(skew(2, 1), skew(0, 2), skew(1, 0));
  };

  const double t = 0.3;
  const double h = 1e-4;
  const double h2 = 1e-3;
  robotarm::BodyRates velocity;
  velocity.yaw = 0.8 + 1.0 * t;
  velocity.hip_height = 0.2 - 1.2 * t;
  velocity.hip_bend = 0.9 + 1.4 * t;
  robotarm::BodyRates acceleration;
  acceleration.yaw = 1.0;
  acceleration.hip_height = -1.2;
  acceleration.hip_bend = 1.4;
  const robotarm::BaseMotion base = robotarm::shoulder_motion(body, bend(t), velocity, acceleration, lateral);

  const Eigen::Vector3d accel_world = (shoulder(t + h) - 2.0 * shoulder(t) + shoulder(t - h)) / (h * h);
  const Eigen::Vector3d accel = arm_frame(t).transpose() * accel_world;
  const Eigen::Vector3d omega = omega_in_arm(t, h);
  const Eigen::Vector3d omega_dot = (omega_in_arm(t + h2, h) - omega_in_arm(t - h2, h)) / (2.0 * h2);
  for (int i = 0; i < 3; i++) {
    EXPECT_NEAR(base.linear_acceleration(i), accel(i), 1e-4) << "linear acceleration " << i;
    EXPECT_NEAR(base.angular_velocity(i), omega(i), 1e-6) << "angular velocity " << i;
    EXPECT_NEAR(base.angular_acceleration(i), omega_dot(i), 1e-4) << "angular acceleration " << i;
  }
}

TEST(ShoulderMotion, AStillBodyLeavesTheBaseStill) {
  const robotarm::BaseMotion base = robotarm::shoulder_motion(BodyGeometry(), 0.5, {}, {}, 0.2);
  EXPECT_NEAR(base.linear_acceleration.norm(), 0.0, 1e-12);
  EXPECT_NEAR(base.angular_velocity.norm(), 0.0, 1e-12);
  EXPECT_NEAR(base.angular_acceleration.norm(), 0.0, 1e-12);
}

TEST(ShoulderMotion, TheLiftAcceleratingIsTheShoulderAccelerating) {
  robotarm::BodyRates acceleration;
  acceleration.hip_height = 1.5;
  const robotarm::BaseMotion base = robotarm::shoulder_motion(BodyGeometry(), 0.0, {}, acceleration, 0.2);
  EXPECT_NEAR(base.linear_acceleration.y(), 1.5, 1e-12);
  EXPECT_NEAR(base.linear_acceleration.x(), 0.0, 1e-12);
}

TEST(ShoulderMotion, AMirroredArmSeesTheSameInPlaneMotion) {
  // The left arm, mirrored z -> -z, with the shoulder on the other side:
  // the same forward/up acceleration... except what the waist's turn adds
  // through the lateral offset, which pushes one shoulder forward and the
  // other back.
  robotarm::BodyRates velocity;
  velocity.hip_bend = 0.6;
  robotarm::BodyRates acceleration;
  acceleration.hip_bend = 0.9;
  acceleration.hip_height = 0.4;
  const BodyGeometry body;
  const robotarm::BaseMotion right = robotarm::shoulder_motion(body, 0.3, velocity, acceleration, 0.2);
  const robotarm::BaseMotion left = robotarm::shoulder_motion(body, 0.3, velocity, acceleration, -0.2, true);
  EXPECT_NEAR(left.linear_acceleration.x(), right.linear_acceleration.x(), 1e-12);
  EXPECT_NEAR(left.linear_acceleration.y(), right.linear_acceleration.y(), 1e-12);
  EXPECT_NEAR(left.angular_velocity.z(), right.angular_velocity.z(), 1e-12);

  robotarm::BodyRates turning;
  turning.yaw = 2.0;
  const double right_forward = robotarm::shoulder_motion(body, 0.0, {}, turning, 0.2).linear_acceleration.x();
  const double left_forward = robotarm::shoulder_motion(body, 0.0, {}, turning, -0.2, true).linear_acceleration.x();
  EXPECT_NEAR(right_forward, 2.0 * 0.2, 1e-12);
  EXPECT_NEAR(left_forward, -right_forward, 1e-12);
}

namespace {

double static_ratio(const ArmConfig &config, const robotarm::BodyPose &pose, double payload) {
  const Eigen::Vector3d gravity(9.81 * std::sin(pose.hip_bend), -9.81 * std::cos(pose.hip_bend), 0.0);
  const Eigen::VectorXd tau = robotarm::static_joint_torques(robotarm::to_arm_model(config), pose.arm,
                                                             robotarm::to_link_masses(config), payload, gravity);
  double ratio = 0.0;
  for (size_t i = 0; i < config.joints.size(); i++) {
    ratio = std::max(ratio, std::abs(tau(static_cast<Eigen::Index>(i))) / config.joints[i].torque_limit);
  }
  return ratio;
}

} // namespace

TEST(MoveLoads, StayingPutIsTheStaticLoad) {
  const ArmConfig config = humanoid_arm();
  robotarm::BodyPose pose;
  pose.hip_bend = 0.4;
  pose.arm = {-0.5, 1.0, 0.2};
  const robotarm::MoveLoads loads =
      robotarm::check_move_loads(config, BodyGeometry(), pose, pose, 1.0, 3.0, BodyGeometry().shoulder_lateral);
  EXPECT_NEAR(loads.peak_load_ratio, static_ratio(config, pose, 3.0), 1e-9);
}

TEST(MoveLoads, FindsTheHeaviestPointInTheMiddleOfAMove) {
  // Swinging a straight arm from hanging low to raised high passes
  // through level, where holding it is hardest - neither end shows that.
  const ArmConfig config = humanoid_arm();
  robotarm::BodyPose low;
  low.hip_bend = 0.0;
  low.arm = {-1.3, 0.0, 0.0};
  robotarm::BodyPose high = low;
  high.arm = {1.3, 0.0, 0.0};
  robotarm::BodyPose level = low;
  level.arm = {0.0, 0.0, 0.0};
  const double payload = 4.0;

  const robotarm::MoveLoads slow =
      robotarm::check_move_loads(config, BodyGeometry(), low, high, 20.0, payload, BodyGeometry().shoulder_lateral);
  EXPECT_GT(slow.peak_load_ratio, 2.0 * std::max(static_ratio(config, low, payload), static_ratio(config, high, payload)));
  EXPECT_NEAR(slow.peak_load_ratio, static_ratio(config, level, payload), 0.01); // slow: nearly static
  EXPECT_NEAR(slow.worst_time, 10.0, 1.0);
  EXPECT_EQ(slow.worst_joint, 0u);
}

TEST(MoveLoads, MovingFasterLoadsTheJointsMore) {
  const ArmConfig config = humanoid_arm();
  robotarm::BodyPose from;
  from.hip_height = 0.9;
  from.arm = {-0.3, 0.8, 0.0};
  robotarm::BodyPose to = from;
  to.yaw = 1.2;
  to.hip_height = 0.6;
  to.hip_bend = 0.5;
  to.arm = {-0.9, 0.4, 0.3};
  const double lateral = BodyGeometry().shoulder_lateral;
  const double fast = robotarm::check_move_loads(config, BodyGeometry(), from, to, 0.5, 5.0, lateral).peak_load_ratio;
  const double slow = robotarm::check_move_loads(config, BodyGeometry(), from, to, 3.0, 5.0, lateral).peak_load_ratio;
  EXPECT_GT(fast, slow + 0.05);
}

namespace {

// The limits TaskController moves the body and arm with.
robotarm::MotionLimits app_limits() {
  robotarm::MotionLimits limits;
  limits.body_speed = {1.8, 0.45, 1.2};
  limits.body_acceleration = {6.0, 2.0, 5.0};
  limits.joint_speed = 2.6;
  limits.joint_acceleration = 10.0;
  limits.roll_speed = 3.5;
  limits.roll_acceleration = 20.0;
  return limits;
}

// Lifting something from low in front up to chest height: crouched and
// leaning forward to straighter and taller, the arm folding in.
void lift_move(robotarm::BodyPose &from, robotarm::BodyPose &to) {
  from.hip_height = 0.55;
  from.hip_bend = 0.5;
  from.arm = {-0.9, 0.3, 0.2};
  to = from;
  to.yaw = 0.4;
  to.hip_height = 0.85;
  to.hip_bend = 0.1;
  to.arm = {-0.2, 1.1, -0.3};
}

} // namespace

TEST(TimeOptimalMove, ALightMoveGoesAsFastAsTheSpeedLimitsAllow) {
  // Only the shoulder turns, by 1 rad, holding nothing: no joint comes
  // near 90 %, so the speed (2.6 rad/s) and acceleration (10 rad/s^2)
  // limits set the time - a trapezoid: 0.26 s speeding up, 0.26 s
  // slowing down, and 1 - 2*0.338 rad cruising at 2.6 in between.
  const ArmConfig config = humanoid_arm();
  robotarm::BodyPose from;
  from.arm = {-0.5, 0.8, 0.0};
  robotarm::BodyPose to = from;
  to.arm = {0.5, 0.8, 0.0};
  const robotarm::TimedMove move = robotarm::time_optimal_move(config, BodyGeometry(), from, to, 0.0,
                                                               BodyGeometry().shoulder_lateral, app_limits(), 0.9);
  ASSERT_TRUE(move.ok);
  EXPECT_NEAR(move.timing.duration(), 0.52 + (1.0 - 0.676) / 2.6, 0.01);
  EXPECT_LT(move.loads.peak_load_ratio, 0.9);
}

TEST(TimeOptimalMove, AHeavyMoveRidesTheLoadLimitButNeverPassesIt) {
  // With 9 kg in the hand the joints, not the speed limits, set the pace:
  // the timing pushes the worst joint right up to 90 % - checked here
  // between its grid points, densely - and takes longer than moving empty.
  const ArmConfig config = humanoid_arm();
  robotarm::BodyPose from, to;
  lift_move(from, to);
  const double lateral = BodyGeometry().shoulder_lateral;
  const robotarm::TimedMove empty =
      robotarm::time_optimal_move(config, BodyGeometry(), from, to, 0.0, lateral, app_limits(), 0.9);
  const robotarm::TimedMove heavy =
      robotarm::time_optimal_move(config, BodyGeometry(), from, to, 9.0, lateral, app_limits(), 0.9);
  ASSERT_TRUE(empty.ok);
  ASSERT_TRUE(heavy.ok);
  EXPECT_GT(heavy.timing.duration(), empty.timing.duration());

  const robotarm::MoveLoads dense =
      robotarm::check_move_loads(config, BodyGeometry(), from, to, heavy.timing, 9.0, lateral, false, 4000);
  EXPECT_GT(dense.peak_load_ratio, 0.89); // it uses what it's allowed
  EXPECT_LE(dense.peak_load_ratio, 0.9 + 1e-3);
  EXPECT_NEAR(heavy.loads.peak_load_ratio, 0.9, 1e-6); // and says so
}

TEST(TimeOptimalMove, BeatsEverySafeMinimumJerkMove) {
  // The shortest minimum-jerk move that keeps the same limits - 90 %
  // torque, and the speed and acceleration limits at its peaks (1.875 and
  // 5.77 times the average) - found by bisection, is slower: the optimal
  // timing spends its whole time at one limit or another.
  const ArmConfig config = humanoid_arm();
  robotarm::BodyPose from, to;
  lift_move(from, to);
  const double lateral = BodyGeometry().shoulder_lateral;
  const double mass = 9.0;
  const robotarm::TimedMove optimal =
      robotarm::time_optimal_move(config, BodyGeometry(), from, to, mass, lateral, app_limits(), 0.9);
  ASSERT_TRUE(optimal.ok);

  const robotarm::MotionLimits limits = app_limits();
  auto safe = [&](double duration) {
    const double speed = 1.875 / duration;
    const double accel = 10.0 / std::sqrt(3.0) / (duration * duration);
    for (size_t i = 0; i < 3; i++) {
      const double change = std::abs(to.arm[i] - from.arm[i]);
      if (change * speed > limits.joint_speed || change * accel > limits.joint_acceleration) {
        return false;
      }
    }
    const double moves[] = {to.yaw - from.yaw, to.hip_height - from.hip_height, to.hip_bend - from.hip_bend};
    const double speeds[] = {limits.body_speed.yaw, limits.body_speed.hip_height, limits.body_speed.hip_bend};
    const double accels[] = {limits.body_acceleration.yaw, limits.body_acceleration.hip_height,
                             limits.body_acceleration.hip_bend};
    for (size_t i = 0; i < 3; i++) {
      if (std::abs(moves[i]) * speed > speeds[i] || std::abs(moves[i]) * accel > accels[i]) {
        return false;
      }
    }
    return robotarm::check_move_loads(config, BodyGeometry(), from, to, duration, mass, lateral, false, 200)
               .peak_load_ratio <= 0.9;
  };
  double fast = 0.05;
  double slow = 10.0;
  ASSERT_TRUE(safe(slow));
  for (int i = 0; i < 25; i++) {
    const double mid = 0.5 * (fast + slow);
    (safe(mid) ? slow : fast) = mid;
  }
  EXPECT_LT(optimal.timing.duration(), 0.95 * slow);
}

TEST(TimeOptimalMove, RefusesWhatNoTimingCanCarryAndSaysWhichJoint) {
  // 20 kg held straight out: the elbow (76 N*m of its 45) is past its
  // limit just holding it at the start - no speed, fast or slow, makes the
  // move possible.
  const ArmConfig config = humanoid_arm();
  robotarm::BodyPose from;
  from.arm = {0.0, 0.0, 0.0};
  robotarm::BodyPose to = from;
  to.arm = {0.3, 0.2, 0.0};
  const robotarm::TimedMove move = robotarm::time_optimal_move(config, BodyGeometry(), from, to, 20.0,
                                                               BodyGeometry().shoulder_lateral, app_limits(), 0.9);
  EXPECT_FALSE(move.ok);
  EXPECT_EQ(move.loads.worst_joint, 1u);
  EXPECT_GT(move.loads.peak_load_ratio, 1.5);
}

TEST(TimeOptimalMove, StayingPutTakesNoTime) {
  robotarm::BodyPose pose;
  pose.arm = {-0.5, 1.0, 0.2};
  const robotarm::TimedMove move = robotarm::time_optimal_move(humanoid_arm(), BodyGeometry(), pose, pose, 2.0,
                                                               BodyGeometry().shoulder_lateral, app_limits(), 0.9);
  EXPECT_TRUE(move.ok);
  EXPECT_DOUBLE_EQ(move.timing.duration(), 0.0);
}
