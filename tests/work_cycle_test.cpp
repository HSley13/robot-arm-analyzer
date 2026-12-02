// Verifies the work-cell analysis on the shipped cell: the plan puts the
// gripper on the stations and closes its loop, the speed override meets
// the takt exactly, the loads behave (RMS under peak, slower and lighter
// load less, never past the 90 % the moves are timed for), and the
// heaviest part found is the edge of what keeps up.
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "robotarm/arm_config.hpp"
#include "robotarm/work_cycle.hpp"

using robotarm::ArmConfig;
using robotarm::BodyGeometry;
using robotarm::CycleLoads;
using robotarm::CyclePlan;
using robotarm::WorkCell;

namespace {

ArmConfig warehouse_arm() {
  return robotarm::to_warehouse_arm(
      robotarm::load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json"));
}

WorkCell shipped_cell() {
  return robotarm::load_work_cell(std::string(PROJECT_ROOT_DIR) + "/config/cells/conveyor_to_fixture.json");
}

double rms_of_first_joint(const ArmConfig &config, const WorkCell &cell, double kg) {
  const CyclePlan plan = robotarm::plan_work_cycle(config, BodyGeometry(), cell, kg);
  EXPECT_TRUE(plan.ok) << plan.reason;
  return robotarm::cycle_loads(config, BodyGeometry(), plan, 0.5).joints[0].rms_torque;
}

} // namespace

TEST(WorkCell, LoadsTheShippedCell) {
  const WorkCell cell = shipped_cell();
  EXPECT_DOUBLE_EQ(cell.payload_kg, 2.0);
  EXPECT_DOUBLE_EQ(cell.takt_seconds, 5.0);
  EXPECT_EQ(cell.pick.kind, "counter");
  EXPECT_NEAR(cell.pick_point().y(), 0.92 + 0.125, 1e-12);
}

TEST(WorkCell, AMissingFieldIsNamed) {
  nlohmann::json document = {{"part", {{"mass_kg", 1.0}}},
                             {"takt_seconds", 3.0},
                             {"stations", {{"pick", {{"x", 0.5}, {"z", 0.3}, {"surface_height", 0.9}}}}}};
  try {
    robotarm::parse_work_cell(document);
    FAIL() << "a cell without a place station parsed";
  } catch (const std::runtime_error &error) {
    EXPECT_NE(std::string(error.what()).find("'place'"), std::string::npos) << error.what();
  }
}

TEST(WorkCycle, PutsTheGripperOnTheStationsAndClosesTheLoop) {
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const CyclePlan plan = robotarm::plan_work_cycle(config, BodyGeometry(), cell, cell.payload_kg);
  ASSERT_TRUE(plan.ok) << plan.reason;
  ASSERT_EQ(plan.steps.size(), 8u);

  for (const robotarm::CycleStep &step : plan.steps) {
    if (step.grips) {
      EXPECT_NEAR((robotarm::grip_point_in_world(config, BodyGeometry(), step.to, 0.0, cell.gripper_reach) -
                   cell.pick_point())
                      .norm(),
                  0.0, 0.005);
    }
    if (step.releases) {
      EXPECT_NEAR((robotarm::grip_point_in_world(config, BodyGeometry(), step.to, 0.0, cell.gripper_reach) -
                   cell.place_point())
                      .norm(),
                  0.0, 0.005);
    }
  }
  // It holds the part from the grip to the release, and only then.
  EXPECT_DOUBLE_EQ(plan.steps[0].payload_kg, 0.0);
  EXPECT_DOUBLE_EQ(plan.steps[3].payload_kg, cell.payload_kg);
  EXPECT_DOUBLE_EQ(plan.steps[7].payload_kg, 0.0);
  // And the cycle ends where it starts, ready for the next part.
  const robotarm::BodyPose &first = plan.steps.front().from;
  const robotarm::BodyPose &last = plan.steps.back().to;
  EXPECT_DOUBLE_EQ(first.yaw, last.yaw);
  EXPECT_DOUBLE_EQ(first.hip_height, last.hip_height);
  EXPECT_EQ(first.arm, last.arm);
}

TEST(WorkCycle, TheSpeedOverrideMeetsTheTaktExactly) {
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const CyclePlan plan = robotarm::plan_work_cycle(config, BodyGeometry(), cell, cell.payload_kg);
  ASSERT_TRUE(plan.ok) << plan.reason;

  const double speed = robotarm::speed_for_cycle_time(plan, cell.takt_seconds);
  ASSERT_GT(speed, 0.0);
  EXPECT_LE(speed, 1.0);
  EXPECT_NEAR(robotarm::cycle_seconds(plan, speed), cell.takt_seconds, 1e-9);
  EXPECT_DOUBLE_EQ(robotarm::speed_for_cycle_time(plan, plan.fastest_seconds()), 1.0);
  EXPECT_DOUBLE_EQ(robotarm::speed_for_cycle_time(plan, plan.fastest_seconds() - 0.1), 0.0); // can't keep up

  // Played through, the cycle starts at the first step's start and ends
  // at the last one's end.
  EXPECT_EQ(robotarm::cycle_state(plan, speed, 0.0).step, 0u);
  EXPECT_DOUBLE_EQ(robotarm::cycle_state(plan, speed, 0.0).path.s, 0.0);
  const robotarm::CycleState end = robotarm::cycle_state(plan, speed, cell.takt_seconds);
  EXPECT_EQ(end.step, plan.steps.size() - 1);
  EXPECT_DOUBLE_EQ(end.path.s, 1.0);
}

TEST(WorkCycle, LoadsBehave) {
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const CyclePlan plan = robotarm::plan_work_cycle(config, BodyGeometry(), cell, cell.payload_kg);
  ASSERT_TRUE(plan.ok) << plan.reason;

  const CycleLoads full = robotarm::cycle_loads(config, BodyGeometry(), plan, 1.0);
  const CycleLoads slow = robotarm::cycle_loads(config, BodyGeometry(), plan, 0.5);
  ASSERT_EQ(full.joints.size(), 3u);
  for (size_t i = 0; i < 3; i++) {
    EXPECT_LE(full.joints[i].rms_torque, full.joints[i].peak_torque);
    EXPECT_LE(full.joints[i].peak_ratio, 0.9 + 1e-3); // what its moves are timed for
    EXPECT_LE(slow.joints[i].peak_torque, full.joints[i].peak_torque + 1e-9);
    EXPECT_FALSE(full.joints[i].peak_step.empty());
  }
  // Holding the arm up against gravity takes torque all cycle long.
  EXPECT_GT(full.joints[0].rms_torque, 0.2 * full.joints[0].peak_torque);
  // A heavier part costs the motors more.
  EXPECT_GT(rms_of_first_joint(config, cell, 3.0), rms_of_first_joint(config, cell, 1.0));
}

TEST(WorkCycle, TheHeaviestPartIsTheEdgeOfKeepingUp) {
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const double heaviest = robotarm::max_payload_for_cycle_time(config, BodyGeometry(), cell, cell.takt_seconds);
  ASSERT_GT(heaviest, cell.payload_kg);
  const CyclePlan at_edge = robotarm::plan_work_cycle(config, BodyGeometry(), cell, heaviest);
  ASSERT_TRUE(at_edge.ok) << at_edge.reason;
  EXPECT_LE(at_edge.fastest_seconds(), cell.takt_seconds);
  const CyclePlan past_it = robotarm::plan_work_cycle(config, BodyGeometry(), cell, heaviest + 0.1);
  EXPECT_FALSE(past_it.ok && past_it.fastest_seconds() <= cell.takt_seconds);
}
