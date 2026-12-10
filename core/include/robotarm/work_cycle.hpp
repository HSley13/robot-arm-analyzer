#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include "robotarm/arm_config.hpp"
#include "robotarm/clearance.hpp"
#include "robotarm/move_path.hpp"
#include "robotarm/pick_planner.hpp"
#include "robotarm/time_optimal.hpp"

namespace robotarm {

// A production cell's pick-and-place job, and what it asks of the arm's
// joints.
//
// The job: parts arrive at a pick station (an infeed conveyor's end, a
// tray), the arm takes each one from above with its parallel gripper and
// sets it in a place station (a fixture, the next machine's input), then
// goes back for the next - over and over, once per cycle. The line runs at
// a fixed rhythm, the takt time: one part every `takt_seconds`. Two
// questions matter when choosing (or checking) an arm for that job:
//
//   * can it keep up - is its fastest cycle within the takt time, and
//   * what does it cost its motors - each joint's PEAK torque (must stay
//     under what the drive can deliver at any instant) and its RMS torque
//     over a whole cycle (the heat the motor has to get rid of, which is
//     what its continuous rating is about; a motor that peaks fine can
//     still overheat over a shift).
//
// Here a cycle is planned the way a robot programmer would set it up:
// plan_grasp finds the least-loaded whole-body pose at each station; the
// gripper comes down onto the part, and leaves, along a straight vertical
// line (a linear move, MoveL - gripper_line_path) from a point above it;
// between the stations the arm takes a joint move (MoveJ, the fastest way
// round). Every move is timed by jerk_limited_path, and checked all the
// way along for clearance from both stations and the floor
// (path_clearance). The cycle then runs at a speed override (as a real
// robot controller's: every move's timing stretched by 1/override, the
// dwells unchanged) slow enough to just meet the takt time.

// One station: where on the floor, its size, and the height of the
// surface the part stands on - a box from the floor up, for the clearance
// checks. `kind` is only for showing it ("counter", "table").
struct WorkStation {
  std::string name;
  std::string kind;
  double x = 0.0;            // m, world (the 3D view's: +Y up, waist axis at the origin), its center
  double z = 0.0;            // m
  double width = 0.0;        // m, along the world's X
  double depth = 0.0;        // m, along Z
  double surface_height = 0; // m above the floor

  Obstacle obstacle() const;
};

struct WorkCell {
  std::string name;
  std::string part_type = "box"; // for showing it
  double payload_kg = 2.0;
  double part_width = 0.064;       // m, its footprint (square)
  double part_height = 0.16;       // m
  double part_grip_height = 0.125; // m, where the gripper takes the part, above its base
  double gripper_reach = 0.075;    // m, the gripper fingers' center past the arm's flange
  double approach_height = 0.10;   // m, approached and left straight down / up from this far above
  double grip_seconds = 0.3;       // closing the gripper
  double release_seconds = 0.3;    // opening it
  double takt_seconds = 4.0;       // the line's rhythm: one part this often
  double clearance = 0.01;         // m, the least gap the arm keeps from the stations and the floor
  WorkStation pick;
  WorkStation place;

  // Where the gripper's center has to be to take / leave the part.
  Eigen::Vector3d pick_point() const;
  Eigen::Vector3d place_point() const;
};

// Parses / reads a work cell file (see config/cells/). Throws
// std::runtime_error naming the field on anything missing or malformed.
WorkCell parse_work_cell(const nlohmann::json &document);
WorkCell load_work_cell(const std::filesystem::path &path);

// One step of the cycle: a move along `path` (timing.duration() > 0) or
// holding still at `from` == `to` for hold_seconds (closing / opening the
// gripper). `payload_kg` is what the gripper holds during it; `linear`
// says the gripper travels a straight line (MoveL) rather than the joints
// (MoveJ); `clearance` is how close it comes to the stations and floor.
struct CycleStep {
  std::string name;
  BodyPose from;
  BodyPose to;
  double payload_kg = 0.0;
  MovePath path;
  bool linear = false;
  PathClearance clearance;
  PathTiming timing;
  double time_optimal_seconds = 0.0; // the move without its jerk limits
  double hold_seconds = 0.0;
  bool grips = false;    // the part is taken at the end of this step
  bool releases = false; // and let go of at the end of this one
};

// The cycle, as a loop from above the pick station back to it:
//   down to pick -> grip -> lift -> transfer -> down to place -> release
//   -> up from place -> return.
// The moves at the stations are linear (straight up and down) where the
// arm allows it - a three-joint planar arm - and joint moves otherwise.
// Every move as fast as jerk_limited_path allows (under `load_limit` of
// each joint's torque limit, within the motion limits, jerk included -
// time-optimal, then ramped). ok false, and
// `reason` says why, if a station is out of reach, a move impossible, or
// one would bring the arm closer than the cell's clearance to a station or
// the floor (or put the part into one).
struct CyclePlan {
  bool ok = false;
  std::string reason;
  std::vector<CycleStep> steps;
  double move_seconds = 0.0; // the moves at full speed
  // The same without jerk limits: what the ramps cost is the difference.
  double time_optimal_move_seconds = 0.0;
  double hold_seconds = 0.0; // the gripper's dwells

  // The fastest cycle: full speed, plus the dwells.
  double fastest_seconds() const { return move_seconds + hold_seconds; }
};

CyclePlan plan_work_cycle(const ArmConfig &config, const BodyGeometry &body, const WorkCell &cell,
                          double payload_kg, const MotionLimits &limits = {}, double load_limit = 0.9);

// The speed override (0..1] that makes the cycle take `cycle_seconds`,
// or 0 if even full speed is too slow.
double speed_for_cycle_time(const CyclePlan &plan, double cycle_seconds);

// One joint over a whole cycle: the largest |torque| and when, as a
// fraction of its PEAK rating (torque_limit: what the drive can deliver at
// any instant), and the root-mean-square torque as a fraction of its
// CONTINUOUS rating (continuous_rating(): what the motor can keep up
// without overheating - run over a cycle after cycle, the RMS is the
// steady torque that heats it the same).
struct JointCycleLoad {
  double peak_torque = 0.0;
  double peak_ratio = 0.0; // of the peak rating
  double peak_time = 0.0;  // s into the cycle
  std::string peak_step;   // during which step
  double rms_torque = 0.0;
  double rms_ratio = 0.0; // of the continuous rating
};

struct CycleLoads {
  double cycle_seconds = 0.0;
  double speed = 1.0;
  std::vector<JointCycleLoad> joints;
};

// Runs the plan once at `speed` (see speed_for_cycle_time) and measures
// every joint, sampling every `dt` seconds.
CycleLoads cycle_loads(const ArmConfig &config, const BodyGeometry &body, const CyclePlan &plan, double speed,
                       double dt = 0.002);

// Where in a cycle run at `speed` the arm is at time t (0..cycle length):
// the step, and the progress along it (its sdot and sddot per second, at
// that speed) - what a controller playing the cycle follows.
struct CycleState {
  size_t step = 0;
  PathState path;
};
CycleState cycle_state(const CyclePlan &plan, double speed, double t);
double cycle_seconds(const CyclePlan &plan, double speed);

// Why the arm can't cycle a `kg` part within `cycle_seconds` - empty if it
// can: a plan is impossible (plan_work_cycle's reason: too heavy for a
// joint's peak, out of reach, no clearance), the fastest cycle is slower,
// or at the speed that meets it a joint's RMS torque is over its
// continuous rating (it would overheat).
std::string cycle_limit(const ArmConfig &config, const BodyGeometry &body, const WorkCell &cell, double kg,
                        double cycle_seconds, const MotionLimits &limits = {}, double load_limit = 0.9);

// The heaviest part (kg, to within `tolerance`) the arm can cycle within
// `cycle_seconds` - every joint under `load_limit` of its peak rating at
// every instant, and its RMS within its continuous rating (cycle_limit) -
// 0 if none can. Searches 0..max_kg: up in `step`s to the first part too
// heavy after one that isn't, then halving that step - the cycle time
// isn't monotonic in the payload (each payload gets its own least-loaded
// poses: an empty gripper's can be slower than a light part's), so a
// plain bisection from 0 could stop at the wrong end.
double max_payload_for_cycle_time(const ArmConfig &config, const BodyGeometry &body, const WorkCell &cell,
                                  double cycle_seconds, const MotionLimits &limits = {}, double load_limit = 0.9,
                                  double max_kg = 30.0, double tolerance = 0.05, double step = 0.5);

} // namespace robotarm
