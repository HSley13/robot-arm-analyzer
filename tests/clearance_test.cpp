// Verifies the clearance check: distances to a box, a move that sweeps
// the arm through a table caught mid-way while its ends are clear, a part
// set down touching its surface, and the floor.
#include <string>

#include <gtest/gtest.h>

#include "robotarm/arm_config.hpp"
#include "robotarm/clearance.hpp"
#include "robotarm/units.hpp"

using robotarm::ArmConfig;
using robotarm::BodyGeometry;
using robotarm::BodyPose;
using robotarm::Obstacle;

namespace {

ArmConfig warehouse_arm() {
  return robotarm::to_warehouse_arm(
      robotarm::load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json"));
}

// A 50 x 50 cm table, `height` high, centered at (x, z).
Obstacle table(double x, double z, double height) {
  return {"the table", {x - 0.25, 0.0, z - 0.25}, {x + 0.25, height, z + 0.25}};
}

} // namespace

TEST(Clearance, DistanceToABox) {
  const Obstacle box{"box", {0.0, 0.0, 0.0}, {1.0, 1.0, 1.0}};
  EXPECT_DOUBLE_EQ(robotarm::distance_to_box({0.5, 0.5, 0.5}, box), 0.0); // inside
  EXPECT_DOUBLE_EQ(robotarm::distance_to_box({0.5, 1.5, 0.5}, box), 0.5); // above a face
  EXPECT_NEAR(robotarm::distance_to_box({2.0, 2.0, 0.5}, box), std::sqrt(2.0), 1e-12); // off an edge
}

TEST(Clearance, CatchesAMoveThatSweepsThroughATableBetweenClearEnds) {
  // The arm swings from straight out ahead to straight out sideways, the
  // waist turning a quarter turn at hip height 0.8 (shoulder 1.25 m high):
  // a table rising to 1.3 m between the two directions is in the way
  // mid-turn, though neither end pose touches it.
  const ArmConfig config = warehouse_arm();
  BodyPose ahead;
  ahead.hip_height = 0.8;
  ahead.arm = {0.0, 0.0, 0.0};
  BodyPose side = ahead;
  side.yaw = robotarm::kPi / 2.0;
  const robotarm::MovePath sweep = robotarm::straight_path(ahead, side);
  const std::vector<Obstacle> in_the_way = {table(0.55, -0.55, 1.3)};

  const robotarm::MovePath stay_ahead = robotarm::straight_path(ahead, ahead);
  const robotarm::MovePath stay_side = robotarm::straight_path(side, side);
  EXPECT_GT(robotarm::path_clearance(config, BodyGeometry(), stay_ahead, in_the_way, nullptr).arm.gap, 0.0);
  EXPECT_GT(robotarm::path_clearance(config, BodyGeometry(), stay_side, in_the_way, nullptr).arm.gap, 0.0);

  const robotarm::PathClearance swept = robotarm::path_clearance(config, BodyGeometry(), sweep, in_the_way, nullptr);
  EXPECT_LT(swept.arm.gap, 0.0);
  EXPECT_EQ(swept.arm.obstacle, "the table");
  EXPECT_GT(swept.arm.s, 0.1);
  EXPECT_LT(swept.arm.s, 0.9);

  // Lower, the same table is clear all the way.
  EXPECT_GT(robotarm::path_clearance(config, BodyGeometry(), sweep, {table(0.55, -0.55, 0.8)}, nullptr).arm.gap,
            0.1);
}

TEST(Clearance, APartSetDownTouchesItsSurfaceAndNoMore) {
  // The gripper pointing down over a table, a part hanging from it whose
  // bottom is exactly on the table top.
  const ArmConfig config = warehouse_arm();
  robotarm::GraspTarget target;
  target.grip_point = {0.55, 0.72 + 0.125, -0.45};
  target.palmar_offset = 0.0;
  target.forward_offset = 0.075;
  target.hand_angles = {-robotarm::kPi / 2.0};
  const robotarm::PickPlan place = robotarm::plan_grasp(config, BodyGeometry(), target, 0.8);
  ASSERT_TRUE(place.ok) << place.reason;
  const robotarm::CarriedPart part{0.064, 0.16, 0.125};
  const robotarm::PathClearance at =
      robotarm::path_clearance(config, BodyGeometry(), robotarm::straight_path(place.pose, place.pose),
                               {table(0.55, -0.45, 0.72)}, &part);
  EXPECT_NEAR(at.part.gap, 0.0, 1e-3);
  EXPECT_EQ(at.part.obstacle, "the table");
  EXPECT_GT(at.arm.gap, 0.0); // the gripper holds it from above, clear of the table
}

TEST(Clearance, TheFloorCounts) {
  const ArmConfig config = warehouse_arm();
  BodyPose low;
  low.hip_height = 0.25; // shoulder 0.70 m up, the arm hanging straight down: 0.67 m long
  low.arm = {-robotarm::kPi / 2.0, 0.0, 0.0};
  const robotarm::PathClearance clearance =
      robotarm::path_clearance(config, BodyGeometry(), robotarm::straight_path(low, low), {}, nullptr);
  EXPECT_EQ(clearance.arm.obstacle, "the floor");
  EXPECT_LT(clearance.arm.gap, 0.0); // the gripper's fingertips reach past 0.70 m
}
