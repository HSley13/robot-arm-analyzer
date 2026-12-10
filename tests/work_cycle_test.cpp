// Verifies the work-cell analysis on the shipped cell: the plan puts the
// gripper on the stations and closes its loop, the speed override meets
// the takt exactly, the loads behave (RMS under peak, slower and lighter
// load less, never past the 90 % the moves are timed for), and the
// heaviest part found is the edge of what keeps up.
#include <cmath>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "robotarm/arm_config.hpp"
#include "robotarm/work_cycle.hpp"

using robotarm::ArmConfig;
using robotarm::BodyGeometry;
using robotarm::CycleLoads;
using robotarm::CyclePlan;
using robotarm::CycleStep;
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
  EXPECT_DOUBLE_EQ(cell.takt_seconds, 5.5);
  EXPECT_EQ(cell.pick.kind, "counter");
  EXPECT_NEAR(cell.pick_point().y(), 0.92 + 0.125, 1e-12);
}

TEST(WorkCell, AMissingFieldIsNamed) {
  const nlohmann::json pick = {{"x", 0.5}, {"z", 0.3}, {"width", 0.4}, {"depth", 0.4}, {"surface_height", 0.9}};
  const nlohmann::json document = {{"part", {{"mass_kg", 1.0}, {"width", 0.05}, {"height", 0.1}}},
                                   {"takt_seconds", 3.0},
                                   {"stations", {{"pick", pick}}}};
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
  EXPECT_NEAR(first.yaw, last.yaw, 1e-12);
  EXPECT_NEAR(first.hip_height, last.hip_height, 1e-12);
  ASSERT_EQ(first.arm.size(), last.arm.size());
  for (size_t i = 0; i < first.arm.size(); i++) {
    EXPECT_NEAR(first.arm[i], last.arm[i], 1e-12);
  }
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
  // At the 5.5 s takt, time runs out first: a heavier part's moves slow
  // down (its joints reach 90 % of their peak) until the cycle is too long.
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const double heaviest = robotarm::max_payload_for_cycle_time(config, BodyGeometry(), cell, cell.takt_seconds);
  ASSERT_GT(heaviest, cell.payload_kg);
  EXPECT_EQ(robotarm::cycle_limit(config, BodyGeometry(), cell, heaviest, cell.takt_seconds), "");
  const std::string past = robotarm::cycle_limit(config, BodyGeometry(), cell, heaviest + 0.1, cell.takt_seconds);
  EXPECT_NE(past.find("over the 5.50 s takt"), std::string::npos) << past;
}

TEST(WorkCycle, AnEmptyGripperBeingSlowerDoesntHideTheHeaviestPart) {
  // Each payload gets its own least-loaded poses, and with nothing in the
  // gripper they make a slower cycle than a 2 kg part's: at a takt between
  // the two the empty gripper can't keep up, the part can - and the search
  // still finds how much heavier it could be.
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const double empty = robotarm::plan_work_cycle(config, BodyGeometry(), cell, 0.0).fastest_seconds();
  const double part = robotarm::plan_work_cycle(config, BodyGeometry(), cell, 2.0).fastest_seconds();
  ASSERT_GT(empty, part + 0.05);
  const double takt = 0.5 * (empty + part);
  ASSERT_NE(robotarm::cycle_limit(config, BodyGeometry(), cell, 0.0, takt), "");
  ASSERT_EQ(robotarm::cycle_limit(config, BodyGeometry(), cell, 2.0, takt), "");
  const double heaviest = robotarm::max_payload_for_cycle_time(config, BodyGeometry(), cell, takt);
  EXPECT_GE(heaviest, 2.0);
  EXPECT_EQ(robotarm::cycle_limit(config, BodyGeometry(), cell, heaviest, takt), "");
  EXPECT_NE(robotarm::cycle_limit(config, BodyGeometry(), cell, heaviest + 0.1, takt), "");
}

TEST(WorkCycle, EveryMoveRampsItsAccelerations) {
  // Each move within the joints' jerk limit (checked over 10 ms spans of
  // the timing as played), so a little slower than bang-bang.
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const CyclePlan plan = robotarm::plan_work_cycle(config, BodyGeometry(), cell, cell.payload_kg);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_GT(plan.move_seconds, plan.time_optimal_move_seconds + 0.2);
  const robotarm::MotionLimits limits;
  for (const CycleStep &step : plan.steps) {
    if (step.hold_seconds > 0.0) {
      continue;
    }
    EXPECT_GT(step.timing.duration(), step.time_optimal_seconds) << step.name;
    auto accelerations = [&](double t) {
      const robotarm::PathState state = robotarm::sample(step.timing, t);
      const robotarm::PathPoint point = step.path.at(state.s);
      std::vector<double> result;
      for (size_t j = 0; j < point.arm_velocity.size(); j++) {
        result.push_back(point.arm_velocity[j] * state.dds + point.arm_acceleration[j] * state.ds * state.ds);
      }
      return result;
    };
    for (double t = -0.01; t < step.timing.duration(); t += 0.002) {
      const std::vector<double> before = accelerations(t);
      const std::vector<double> after = accelerations(t + 0.01);
      for (size_t j = 0; j < before.size(); j++) {
        EXPECT_LE(std::abs(after[j] - before[j]) / 0.01, limits.joint_jerk * 1.03) << step.name << " at " << t;
      }
    }
  }
}

TEST(WorkCycle, AtASlowerTaktTheMotorsHeatIsTheLimit) {
  // At 8 s a cycle there's time to spare - what stops a heavier part is
  // the shoulder's RMS torque reaching its continuous rating, though its
  // peaks are well under the peak rating.
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const double heaviest = robotarm::max_payload_for_cycle_time(config, BodyGeometry(), cell, 8.0);
  const std::string past = robotarm::cycle_limit(config, BodyGeometry(), cell, heaviest + 0.1, 8.0);
  EXPECT_NE(past.find("continuous rating"), std::string::npos) << past;

  const CyclePlan plan = robotarm::plan_work_cycle(config, BodyGeometry(), cell, heaviest);
  ASSERT_TRUE(plan.ok) << plan.reason;
  const CycleLoads loads =
      robotarm::cycle_loads(config, BodyGeometry(), plan, robotarm::speed_for_cycle_time(plan, 8.0));
  EXPECT_LE(loads.joints[0].rms_ratio, 1.0);
  EXPECT_GT(loads.joints[0].rms_ratio, 0.97); // right at the edge
  EXPECT_LT(loads.joints[0].peak_ratio, 0.9); // the peaks aren't what limits it
}

TEST(WorkCycle, RmsIsJudgedAgainstTheContinuousRatingAndPeaksAgainstThePeak) {
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const CyclePlan plan = robotarm::plan_work_cycle(config, BodyGeometry(), cell, cell.payload_kg);
  ASSERT_TRUE(plan.ok) << plan.reason;
  const CycleLoads loads = robotarm::cycle_loads(config, BodyGeometry(), plan, 1.0);
  for (size_t i = 0; i < 3; i++) {
    EXPECT_NEAR(loads.joints[i].peak_ratio, loads.joints[i].peak_torque / config.joints[i].torque_limit, 1e-12);
    EXPECT_NEAR(loads.joints[i].rms_ratio, loads.joints[i].rms_torque / config.joints[i].continuous_rating(), 1e-12);
  }
}

TEST(WorkCycle, TheGripperGoesStraightUpAndDownAtTheStations) {
  // Linear moves at the stations, keeping the gripper on the vertical
  // line through the part; joint moves between them.
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const CyclePlan plan = robotarm::plan_work_cycle(config, BodyGeometry(), cell, cell.payload_kg);
  ASSERT_TRUE(plan.ok) << plan.reason;
  for (const robotarm::CycleStep &step : plan.steps) {
    if (step.hold_seconds > 0.0) {
      continue;
    }
    const bool at_a_station = step.name != "transfer" && step.name != "return";
    EXPECT_EQ(step.linear, at_a_station) << step.name;
    if (!at_a_station) {
      continue;
    }
    const Eigen::Vector3d start = robotarm::grip_point_in_world(config, BodyGeometry(), step.from, 0.0, cell.gripper_reach);
    double sideways = 0.0;
    for (int i = 0; i <= 200; i++) {
      const Eigen::Vector3d point = robotarm::grip_point_in_world(config, BodyGeometry(), step.path.at(i / 200.0).pose,
                                                                  0.0, cell.gripper_reach);
      sideways = std::max(sideways, std::hypot(point.x() - start.x(), point.z() - start.z()));
    }
    EXPECT_LT(sideways, 0.0005) << step.name; // half a millimetre
  }
}

TEST(WorkCycle, EveryMoveKeepsItsClearance) {
  const ArmConfig config = warehouse_arm();
  const WorkCell cell = shipped_cell();
  const CyclePlan plan = robotarm::plan_work_cycle(config, BodyGeometry(), cell, cell.payload_kg);
  ASSERT_TRUE(plan.ok) << plan.reason;
  for (const robotarm::CycleStep &step : plan.steps) {
    if (step.hold_seconds > 0.0) {
      continue;
    }
    EXPECT_GE(step.clearance.arm.gap, cell.clearance) << step.name << ": " << step.clearance.arm.what;
    EXPECT_GE(step.clearance.part.gap, -0.002) << step.name; // a part being set down touches its surface
  }
}

TEST(WorkCycle, RefusesACellItCantKeepClearOf) {
  WorkCell cell = shipped_cell();
  cell.clearance = 0.5; // half a metre from everything: the gripper can't reach a part like that
  const CyclePlan plan = robotarm::plan_work_cycle(warehouse_arm(), BodyGeometry(), cell, cell.payload_kg);
  EXPECT_FALSE(plan.ok);
  EXPECT_NE(plan.reason.find("too close to"), std::string::npos) << plan.reason;
}
