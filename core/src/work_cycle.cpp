#include "robotarm/work_cycle.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <optional>
#include <stdexcept>

#include "robotarm/units.hpp"

namespace robotarm {

namespace {

const nlohmann::json &field(const nlohmann::json &object, const std::string &name, const std::string &where) {
  if (!object.is_object() || !object.contains(name)) {
    throw std::runtime_error("work cell: " + where + " is missing required field '" + name + "'");
  }
  return object.at(name);
}

double number(const nlohmann::json &object, const std::string &name, const std::string &where) {
  const nlohmann::json &value = field(object, name, where);
  if (!value.is_number()) {
    throw std::runtime_error("work cell: " + where + " field '" + name + "' must be a number");
  }
  return value.get<double>();
}

double number_or(const nlohmann::json &object, const std::string &name, const std::string &where, double fallback) {
  return object.is_object() && object.contains(name) ? number(object, name, where) : fallback;
}

std::string text_or(const nlohmann::json &object, const std::string &name, const std::string &where,
                    const std::string &fallback) {
  if (!object.is_object() || !object.contains(name)) {
    return fallback;
  }
  if (!object.at(name).is_string()) {
    throw std::runtime_error("work cell: " + where + " field '" + name + "' must be a string");
  }
  return object.at(name).get<std::string>();
}

WorkStation parse_station(const nlohmann::json &stations, const std::string &role) {
  const nlohmann::json &station = field(stations, role, "'stations'");
  const std::string where = "station '" + role + "'";
  WorkStation result;
  result.name = text_or(station, "name", where, role);
  result.kind = text_or(station, "kind", where, "table");
  result.x = number(station, "x", where);
  result.z = number(station, "z", where);
  result.width = number(station, "width", where);
  result.depth = number(station, "depth", where);
  result.surface_height = number(station, "surface_height", where);
  if (result.width <= 0.0 || result.depth <= 0.0) {
    throw std::runtime_error("work cell: " + where + " needs a positive width and depth");
  }
  return result;
}

std::string joint_label(const ArmConfig &config, size_t joint) {
  const std::string &name = config.joints[joint].name;
  return name.empty() ? "Joint " + std::to_string(joint + 1) : name;
}

// A step that goes nowhere: done the moment it starts.
PathTiming standing_still() {
  PathTiming timing;
  timing.ok = true;
  timing.s = {0.0, 1.0};
  timing.x = {0.0, 0.0};
  timing.u = {0.0};
  timing.times = {0.0, 0.0};
  return timing;
}

// The length of a step at a speed override.
double step_seconds(const CycleStep &step, double speed) {
  return step.hold_seconds > 0.0 ? step.hold_seconds : step.timing.duration() / speed;
}

} // namespace

Obstacle WorkStation::obstacle() const {
  return {"the " + name, {x - width / 2.0, 0.0, z - depth / 2.0}, {x + width / 2.0, surface_height, z + depth / 2.0}};
}

Eigen::Vector3d WorkCell::pick_point() const {
  return {pick.x, pick.surface_height + part_grip_height, pick.z};
}

Eigen::Vector3d WorkCell::place_point() const {
  return {place.x, place.surface_height + part_grip_height, place.z};
}

WorkCell parse_work_cell(const nlohmann::json &document) {
  WorkCell cell;
  cell.name = text_or(document, "name", "the cell", "Work cell");
  const nlohmann::json &part = field(document, "part", "the cell");
  cell.part_type = text_or(part, "type", "'part'", cell.part_type);
  cell.payload_kg = number(part, "mass_kg", "'part'");
  cell.part_width = number(part, "width", "'part'");
  cell.part_height = number(part, "height", "'part'");
  cell.part_grip_height = number_or(part, "grip_height", "'part'", cell.part_grip_height);
  if (document.contains("gripper")) {
    const nlohmann::json &gripper = document.at("gripper");
    cell.gripper_reach = number_or(gripper, "reach", "'gripper'", cell.gripper_reach);
    cell.grip_seconds = number_or(gripper, "grip_seconds", "'gripper'", cell.grip_seconds);
    cell.release_seconds = number_or(gripper, "release_seconds", "'gripper'", cell.release_seconds);
  }
  cell.approach_height = number_or(document, "approach_height", "the cell", cell.approach_height);
  cell.clearance = number_or(document, "clearance", "the cell", cell.clearance);
  cell.takt_seconds = number(document, "takt_seconds", "the cell");
  const nlohmann::json &stations = field(document, "stations", "the cell");
  cell.pick = parse_station(stations, "pick");
  cell.place = parse_station(stations, "place");
  if (cell.payload_kg < 0.0 || cell.takt_seconds <= 0.0 || cell.grip_seconds < 0.0 || cell.release_seconds < 0.0) {
    throw std::runtime_error("work cell: masses and times must not be negative, and takt_seconds must be positive");
  }
  return cell;
}

WorkCell load_work_cell(const std::filesystem::path &path) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("work cell: could not open file '" + path.string() + "'");
  }
  nlohmann::json document;
  try {
    file >> document;
  } catch (const nlohmann::json::parse_error &error) {
    throw std::runtime_error("work cell: '" + path.string() + "' is not valid JSON: " + error.what());
  }
  return parse_work_cell(document);
}

CyclePlan plan_work_cycle(const ArmConfig &config, const BodyGeometry &body, const WorkCell &cell,
                          double payload_kg, const MotionLimits &limits, double load_limit) {
  CyclePlan plan;

  // The gripper comes down on the part from above - the warehouse way -
  // holding it centered between its fingers, in the arm's plane.
  auto pose_at = [&](const Eigen::Vector3d &point, double hip_height, const std::string &where,
                     PickPlan &result) {
    GraspTarget target;
    target.grip_point = point;
    target.palmar_offset = 0.0;
    target.forward_offset = cell.gripper_reach;
    target.mass = payload_kg;
    target.hand_angles = {-kPi / 2.0};
    result = plan_grasp(config, body, target, hip_height);
    if (!result.ok) {
      plan.reason = where + ": " + result.reason;
    }
    return result.ok;
  };
  // Each station's pose first; then straight up from it, the arm alone,
  // to where the gripper approaches from (a linear move) - or, for an arm
  // that can't make one, the least-loaded pose up there.
  const Eigen::Vector3d up(0.0, cell.approach_height, 0.0);
  constexpr double kDown = -kPi / 2.0;
  PickPlan pick, place;
  if (!pose_at(cell.pick_point(), 0.8, "at the " + cell.pick.name, pick) ||
      !pose_at(cell.place_point(), pick.pose.hip_height, "at the " + cell.place.name, place)) {
    return plan;
  }
  struct Station {
    BodyPose above;
    std::optional<MovePath> down, up; // the linear moves, when there are
  };
  auto station = [&](const PickPlan &at, const Eigen::Vector3d &point, const std::string &where,
                     Station &result) {
    result.up = gripper_line_path(config, body, at.pose, point + up, kDown, cell.gripper_reach);
    if (result.up) {
      result.above = result.up->end();
      result.down = gripper_line_path(config, body, result.above, point, kDown, cell.gripper_reach);
    }
    if (!result.up || !result.down) {
      result.up.reset();
      result.down.reset();
      PickPlan above;
      if (!pose_at(point + up, at.pose.hip_height, "above the " + where, above)) {
        return false;
      }
      result.above = above.pose;
    }
    return true;
  };
  Station at_pick, at_place;
  if (!station(pick, cell.pick_point(), cell.pick.name, at_pick) ||
      !station(place, cell.place_point(), cell.place.name, at_place)) {
    return plan;
  }

  const std::vector<Obstacle> obstacles = {cell.pick.obstacle(), cell.place.obstacle()};
  const CarriedPart part{cell.part_width, cell.part_height, cell.part_grip_height};
  ArmShape shape;
  shape.gripper_reach = cell.gripper_reach;
  auto move = [&](const std::string &name, const std::optional<MovePath> &linear, const BodyPose &from,
                  const BodyPose &to, double mass) {
    CycleStep step;
    step.name = name;
    step.linear = linear.has_value();
    step.path = linear ? *linear : straight_path(from, to);
    step.from = step.path.start();
    step.to = step.path.end();
    step.payload_kg = mass;
    const TimedMove timed =
        jerk_limited_path(config, body, step.path, mass, body.shoulder_lateral, limits, load_limit);
    step.clearance = path_clearance(config, body, step.path, obstacles, mass > 0.0 ? &part : nullptr, shape);
    char reason[200] = "";
    if (!timed.ok) {
      std::snprintf(reason, sizeof reason, "%s: %s would need %.0f N*m on the way (limit %.0f), even moving slowly",
                    name.c_str(), joint_label(config, timed.loads.worst_joint).c_str(), timed.loads.worst_torque,
                    config.joints[timed.loads.worst_joint].torque_limit);
    } else if (step.clearance.arm.gap < cell.clearance) {
      std::snprintf(reason, sizeof reason, "%s: %s would %s %s", name.c_str(), step.clearance.arm.what.c_str(),
                    step.clearance.arm.gap < 0.0 ? "hit" : "come too close to",
                    step.clearance.arm.obstacle.c_str());
    } else if (step.clearance.part.gap < -0.002) {
      std::snprintf(reason, sizeof reason, "%s: the part would hit %s", name.c_str(),
                    step.clearance.part.obstacle.c_str());
    }
    if (plan.reason.empty()) {
      plan.reason = reason;
    }
    step.timing = timed.timing;
    step.time_optimal_seconds = timed.time_optimal_seconds;
    plan.move_seconds += timed.timing.duration();
    plan.time_optimal_move_seconds += timed.time_optimal_seconds;
    plan.steps.push_back(step);
  };
  auto hold = [&](const std::string &name, const BodyPose &at, double seconds, double mass) {
    CycleStep step;
    step.name = name;
    step.from = at;
    step.to = at;
    step.payload_kg = mass;
    step.path = straight_path(at, at, 1);
    step.timing = standing_still();
    step.hold_seconds = seconds;
    plan.hold_seconds += seconds;
    plan.steps.push_back(step);
    return &plan.steps.back();
  };

  // Closing and opening, the gripper counts as holding the part - the
  // heavier case.
  move("down to pick", at_pick.down, at_pick.above, pick.pose, 0.0);
  hold("grip", plan.steps.back().to, cell.grip_seconds, payload_kg)->grips = true;
  move("lift", at_pick.up, plan.steps.back().to, at_pick.above, payload_kg);
  move("transfer", std::nullopt, plan.steps.back().to, at_place.above, payload_kg);
  move("down to place", at_place.down, at_place.above, place.pose, payload_kg);
  hold("release", plan.steps.back().to, cell.release_seconds, payload_kg)->releases = true;
  move("up from place", at_place.up, plan.steps.back().to, at_place.above, 0.0);
  move("return", std::nullopt, plan.steps.back().to, at_pick.above, 0.0);

  plan.ok = plan.reason.empty();
  return plan;
}

double cycle_seconds(const CyclePlan &plan, double speed) {
  return speed > 0.0 ? plan.move_seconds / speed + plan.hold_seconds : 0.0;
}

double speed_for_cycle_time(const CyclePlan &plan, double seconds) {
  if (!plan.ok || seconds < plan.fastest_seconds()) {
    return 0.0;
  }
  const double for_moves = seconds - plan.hold_seconds;
  return plan.move_seconds > 0.0 ? std::min(1.0, plan.move_seconds / for_moves) : 1.0;
}

CycleState cycle_state(const CyclePlan &plan, double speed, double t) {
  CycleState state;
  for (size_t i = 0; i < plan.steps.size(); i++) {
    const CycleStep &step = plan.steps[i];
    const double length = step_seconds(step, speed);
    if (t < length || i + 1 == plan.steps.size()) {
      state.step = i;
      if (step.hold_seconds <= 0.0) {
        const PathState path = sample(step.timing, std::clamp(t, 0.0, length) * speed);
        state.path = {path.s, path.ds * speed, path.dds * speed * speed};
      } else {
        state.path = {0.0, 0.0, 0.0};
      }
      return state;
    }
    t -= length;
  }
  return state;
}

CycleLoads cycle_loads(const ArmConfig &config, const BodyGeometry &body, const CyclePlan &plan, double speed,
                       double dt) {
  CycleLoads loads;
  loads.speed = speed;
  loads.cycle_seconds = cycle_seconds(plan, speed);
  const size_t n = config.joints.size();
  loads.joints.assign(n, {});
  if (!plan.ok || speed <= 0.0 || loads.cycle_seconds <= 0.0) {
    return loads;
  }

  std::vector<PathDynamics> moves;
  for (const CycleStep &step : plan.steps) {
    moves.emplace_back(config, body, step.path, step.payload_kg, body.shoulder_lateral);
  }

  // Midpoint samples: the RMS is the integral of torque^2 over the cycle,
  // divided by its length.
  const int samples = std::max(1, static_cast<int>(std::ceil(loads.cycle_seconds / dt)));
  const double step_dt = loads.cycle_seconds / samples;
  std::vector<double> squares(n, 0.0);
  for (int k = 0; k < samples; k++) {
    const double t = (k + 0.5) * step_dt;
    const CycleState state = cycle_state(plan, speed, t);
    const Eigen::VectorXd tau = moves[state.step].torques(state.path.s, state.path.ds, state.path.dds);
    for (size_t i = 0; i < n; i++) {
      const double torque = std::abs(tau(static_cast<Eigen::Index>(i)));
      squares[i] += torque * torque * step_dt;
      JointCycleLoad &joint = loads.joints[i];
      if (torque > joint.peak_torque) {
        joint.peak_torque = torque;
        joint.peak_time = t;
        joint.peak_step = plan.steps[state.step].name;
      }
    }
  }
  for (size_t i = 0; i < n; i++) {
    JointCycleLoad &joint = loads.joints[i];
    const double peak = config.joints[i].torque_limit;
    const double continuous = config.joints[i].continuous_rating();
    joint.rms_torque = std::sqrt(squares[i] / loads.cycle_seconds);
    joint.peak_ratio = peak > 0.0 ? joint.peak_torque / peak : 0.0;
    joint.rms_ratio = continuous > 0.0 ? joint.rms_torque / continuous : 0.0;
  }
  return loads;
}

std::string cycle_limit(const ArmConfig &config, const BodyGeometry &body, const WorkCell &cell, double kg,
                        double seconds, const MotionLimits &limits, double load_limit) {
  const CyclePlan plan = plan_work_cycle(config, body, cell, kg, limits, load_limit);
  if (!plan.ok) {
    return plan.reason;
  }
  char reason[200];
  const double speed = speed_for_cycle_time(plan, seconds);
  if (speed <= 0.0) {
    std::snprintf(reason, sizeof reason, "its fastest cycle is %.2f s, over the %.2f s takt", plan.fastest_seconds(),
                  seconds);
    return reason;
  }
  const CycleLoads loads = cycle_loads(config, body, plan, speed, 0.005);
  for (size_t i = 0; i < loads.joints.size(); i++) {
    if (loads.joints[i].rms_ratio > 1.0) {
      std::snprintf(reason, sizeof reason, "%s's RMS torque, %.1f N*m, is over its %.0f N*m continuous rating",
                    joint_label(config, i).c_str(), loads.joints[i].rms_torque,
                    config.joints[i].continuous_rating());
      return reason;
    }
  }
  return {};
}

double max_payload_for_cycle_time(const ArmConfig &config, const BodyGeometry &body, const WorkCell &cell,
                                  double seconds, const MotionLimits &limits, double load_limit, double max_kg,
                                  double tolerance, double step) {
  auto keeps_up = [&](double kg) { return cycle_limit(config, body, cell, kg, seconds, limits, load_limit).empty(); };
  double light = -1.0; // the heaviest that keeps up so far
  double heavy = max_kg;
  bool stopped = false;
  for (double kg = 0.0; kg <= max_kg && !stopped; kg += step) {
    if (keeps_up(kg)) {
      light = kg;
    } else if (light >= 0.0) {
      heavy = kg;
      stopped = true;
    }
  }
  if (light < 0.0) {
    return 0.0;
  }
  if (!stopped && keeps_up(max_kg)) {
    return max_kg;
  }
  while (heavy - light > tolerance) {
    const double mid = 0.5 * (light + heavy);
    (keeps_up(mid) ? light : heavy) = mid;
  }
  return light;
}

} // namespace robotarm
