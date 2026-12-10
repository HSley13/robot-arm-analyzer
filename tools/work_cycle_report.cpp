// Prints what a work cell's pick-and-place cycle asks of the warehouse
// arm's joints: its fastest cycle, the speed override that meets the
// takt time, and each joint's peak and RMS torque against its rating -
// plus the heaviest part it could cycle within the takt.
//
//   work_cycle_report [--cell <file>] [--arm <file>] [--payload <kg>]
//                     [--takt <s>] [--json]
//
// Defaults: config/cells/conveyor_to_fixture.json on config/humanoid_arm.json
// converted to the warehouse arm (to_warehouse_arm), the cell's own payload
// and takt. Exit status 1 if the cell can't be run (out of reach, too
// heavy, too slow for the takt).
#include <cstdio>
#include <cstring>
#include <exception>
#include <string>

#include <nlohmann/json.hpp>

#include "robotarm/arm_config.hpp"
#include "robotarm/work_cycle.hpp"

using namespace robotarm;

namespace {

std::string joint_label(const ArmConfig &config, size_t joint) {
  const std::string &name = config.joints[joint].name;
  return name.empty() ? "Joint " + std::to_string(joint + 1) : name;
}

int usage() {
  std::fprintf(stderr,
               "usage: work_cycle_report [--cell <file>] [--arm <file>] [--payload <kg>] [--takt <s>] [--json]\n");
  return 2;
}

} // namespace

int main(int argc, char **argv) {
  std::string cell_path = std::string(PROJECT_ROOT_DIR) + "/config/cells/conveyor_to_fixture.json";
  std::string arm_path = std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json";
  double payload = -1.0;
  double takt = -1.0;
  bool json = false;
  for (int i = 1; i < argc; i++) {
    const bool has_value = i + 1 < argc;
    if (std::strcmp(argv[i], "--cell") == 0 && has_value) {
      cell_path = argv[++i];
    } else if (std::strcmp(argv[i], "--arm") == 0 && has_value) {
      arm_path = argv[++i];
    } else if (std::strcmp(argv[i], "--payload") == 0 && has_value) {
      payload = std::atof(argv[++i]);
    } else if (std::strcmp(argv[i], "--takt") == 0 && has_value) {
      takt = std::atof(argv[++i]);
    } else if (std::strcmp(argv[i], "--json") == 0) {
      json = true;
    } else {
      return usage();
    }
  }

  ArmConfig config;
  WorkCell cell;
  try {
    config = to_warehouse_arm(load_arm_config(arm_path));
    cell = load_work_cell(cell_path);
  } catch (const std::exception &error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 2;
  }
  if (payload >= 0.0) {
    cell.payload_kg = payload;
  }
  if (takt > 0.0) {
    cell.takt_seconds = takt;
  }

  const BodyGeometry body;
  const CyclePlan plan = plan_work_cycle(config, body, cell, cell.payload_kg);
  if (!plan.ok) {
    std::fprintf(stderr, "%s: can't run the cycle - %s\n", cell.name.c_str(), plan.reason.c_str());
    return 1;
  }
  const double speed = speed_for_cycle_time(plan, cell.takt_seconds);
  const CycleLoads full = cycle_loads(config, body, plan, 1.0);
  const CycleLoads at_takt = speed > 0.0 ? cycle_loads(config, body, plan, speed) : full;
  const double heaviest = max_payload_for_cycle_time(config, body, cell, cell.takt_seconds);
  // What stops a slightly heavier part.
  const std::string heavier_limit = cycle_limit(config, body, cell, heaviest + 0.1, cell.takt_seconds);

  size_t worst = 0;
  for (size_t i = 0; i < at_takt.joints.size(); i++) {
    if (at_takt.joints[i].peak_ratio > at_takt.joints[worst].peak_ratio) {
      worst = i;
    }
  }

  if (json) {
    nlohmann::json report;
    report["cell"] = cell.name;
    report["arm"] = config.name;
    report["payload_kg"] = cell.payload_kg;
    report["takt_seconds"] = cell.takt_seconds;
    report["fastest_cycle_seconds"] = plan.fastest_seconds();
    report["jerk_limit_cost_seconds"] = plan.move_seconds - plan.time_optimal_move_seconds;
    report["meets_takt"] = speed > 0.0;
    report["speed_override"] = speed;
    report["parts_per_hour"] = 3600.0 / (speed > 0.0 ? cell.takt_seconds : plan.fastest_seconds());
    report["max_payload_kg_at_takt"] = heaviest;
    report["heavier_limited_by"] = heavier_limit;
    for (const CycleStep &step : plan.steps) {
      nlohmann::json entry = {{"step", step.name},
                              {"seconds_full_speed", step.hold_seconds > 0.0 ? step.hold_seconds : step.timing.duration()}};
      if (step.hold_seconds <= 0.0) {
        entry["move"] = step.linear ? "MoveL" : "MoveJ";
        entry["arm_clearance_mm"] = 1000.0 * step.clearance.arm.gap;
        entry["closest"] = step.clearance.arm.what + " to " + step.clearance.arm.obstacle;
      }
      report["steps"].push_back(entry);
    }
    for (size_t i = 0; i < config.joints.size(); i++) {
      const JointCycleLoad &joint = at_takt.joints[i];
      report["joints"].push_back({{"joint", joint_label(config, i)},
                                  {"peak_rating_nm", config.joints[i].torque_limit},
                                  {"continuous_rating_nm", config.joints[i].continuous_rating()},
                                  {"peak_nm", joint.peak_torque},
                                  {"peak_pct_of_peak", 100.0 * joint.peak_ratio},
                                  {"peak_during", joint.peak_step},
                                  {"rms_nm", joint.rms_torque},
                                  {"rms_pct_of_continuous", 100.0 * joint.rms_ratio},
                                  {"full_speed_peak_pct", 100.0 * full.joints[i].peak_ratio}});
    }
    std::printf("%s\n", report.dump(2).c_str());
    return speed > 0.0 ? 0 : 1;
  }

  std::printf("Work cell:  %s (%s -> %s)\n", cell.name.c_str(), cell.pick.name.c_str(), cell.place.name.c_str());
  std::printf("Arm:        %s, %zu joints\n", config.name.c_str(), config.joints.size());
  std::printf("Part:       %s, %.2f kg     Takt time: %.2f s\n\n", cell.part_type.c_str(), cell.payload_kg,
              cell.takt_seconds);
  std::printf("Fastest cycle:  %.2f s (moves %.2f s + gripper %.2f s) = %.0f parts/h\n", plan.fastest_seconds(),
              plan.move_seconds, plan.hold_seconds, 3600.0 / plan.fastest_seconds());
  std::printf("Jerk limits:    the moves' acceleration ramps cost %.2f s (time-optimal, bang-bang: moves %.2f s)\n",
              plan.move_seconds - plan.time_optimal_move_seconds, plan.time_optimal_move_seconds);
  if (speed > 0.0) {
    std::printf("At the takt:    %.2f s at a %.0f %% speed override = %.0f parts/h\n\n", at_takt.cycle_seconds,
                100.0 * speed, 3600.0 / cell.takt_seconds);
  } else {
    std::printf("At the takt:    can't keep up - the fastest cycle is %.2f s longer than the takt\n\n",
                plan.fastest_seconds() - cell.takt_seconds);
  }

  std::printf("%-15s %-6s %9s   %s\n", "Step", "Move", "Time", "Closest approach (arm)");
  for (const CycleStep &step : plan.steps) {
    if (step.hold_seconds > 0.0) {
      std::printf("%-15s %-6s %7.2f s\n", step.name.c_str(), "hold", step.hold_seconds);
      continue;
    }
    std::printf("%-15s %-6s %7.2f s   %3.0f mm: %s to %s\n", step.name.c_str(), step.linear ? "MoveL" : "MoveJ",
                step.timing.duration(), 1000.0 * step.clearance.arm.gap, step.clearance.arm.what.c_str(),
                step.clearance.arm.obstacle.c_str());
  }
  std::printf("(times at full speed; MoveL = the gripper on a straight line, MoveJ = a joint move)\n\n");

  // Peak against the peak rating (any instant), RMS against the
  // continuous rating (heat, over a shift).
  std::printf("%-9s %-21s %-21s %-16s %s\n", "", "Peak / peak rating", "RMS / continuous", "Peak during",
              "Peak at full speed");
  for (size_t i = 0; i < config.joints.size(); i++) {
    const JointCycleLoad &joint = at_takt.joints[i];
    std::printf("%-9s %4.1f / %4.1f N·m %3.0f %%  %4.1f / %4.1f N·m %3.0f %%  %-16s %3.0f %%\n",
                joint_label(config, i).c_str(), joint.peak_torque, config.joints[i].torque_limit,
                100.0 * joint.peak_ratio, joint.rms_torque, config.joints[i].continuous_rating(),
                100.0 * joint.rms_ratio, joint.peak_step.c_str(), 100.0 * full.joints[i].peak_ratio);
  }
  std::printf("(%s)\n", speed > 0.0 ? "at the takt" : "at full speed - the takt can't be met");
  std::printf("\nHeaviest part that keeps the %.2f s takt: %.2f kg - heavier, %s.\n", cell.takt_seconds, heaviest,
              heavier_limit.c_str());
  std::printf("Most loaded: %s reaches %.0f %% of its peak torque rating at a %.1f kg payload, and runs at %.0f %% of "
              "its continuous rating.\n",
              joint_label(config, worst).c_str(), 100.0 * at_takt.joints[worst].peak_ratio, cell.payload_kg,
              100.0 * at_takt.joints[worst].rms_ratio);
  return speed > 0.0 ? 0 : 1;
}
