#pragma once

#include <algorithm>
#include <filesystem>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "robotarm/arm_model.hpp"
#include "robotarm/dh.hpp"
#include "robotarm/dynamics.hpp"
#include "robotarm/statics.hpp"

namespace robotarm {

// One joint's full definition as it appears in an arm config file: its DH
// geometry plus the physical properties the statics/dynamics/UI layers
// need. Angles in the JSON are authored in DEGREES (explicit in the field
// names: alpha_deg, theta_offset_deg) and converted to radians at this
// exact boundary - see units.hpp. torque_limit is N*m for a Revolute
// joint, N (a force limit) for a Prismatic one - the same field reused as
// a generic "effort limit" to keep the schema simple.
//
// `inertial` is always populated: if the config gives explicit
// "center_of_mass"/"inertia" fields, those are used verbatim; otherwise
// it defaults to LinkInertial::rod(mass, dh.a) - the documented uniform-
// rod simplification - so an existing Phase 1 config needs no changes to
// work with Phase 2 dynamics.
//
// `name` ("Shoulder", "Elbow", ...) and the min_degrees/max_degrees range
// are optional in the JSON ("name", "min_deg", "max_deg"). The range is
// the joint's mechanical travel - a humanoid elbow can't bend backwards -
// and is enforced by ArmController when posing and by inverse kinematics.
// The defaults (-180..180) mean "no limit", so older configs behave as
// before.
//
// A motor has two torque ratings. torque_limit is the PEAK: the most it
// can deliver at any instant - every gauge and safety check uses it. The
// CONTINUOUS rating ("continuous_torque", optional) is the most it can keep
// up indefinitely without overheating - what a duty cycle's RMS torque is
// judged against. Servo drives typically allow about 3x their continuous
// torque for short peaks. Not given (0), it's taken to equal the peak.
struct JointConfig {
  std::string name;
  DHParameter dh;
  double min_degrees = -180.0;
  double max_degrees = 180.0;
  double mass = 0.0;         // kg, at inertial.center_of_mass
  double torque_limit = 0.0;      // N*m (Revolute) or N (Prismatic), the peak rating
  double continuous_torque = 0.0; // the continuous rating; 0 = not given
  LinkInertial inertial;

  // The continuous rating, never above the peak (which the UI can lower).
  double continuous_rating() const {
    return continuous_torque > 0.0 ? std::min(continuous_torque, torque_limit) : torque_limit;
  }
};

// A full serial-link arm definition, loaded from JSON so the tool works for
// any arm instead of one hardcoded one (the project's core generality goal).
//
// `style` (JSON "style", optional) says how the arm is meant to be shown
// and used: "humanoid" (shoulder / elbow / wrist with a hand),
// "industrial" (any number of joints with a parallel gripper), or empty
// when the config doesn't say.
struct ArmConfig {
  std::string name;
  std::string style;
  std::vector<JointConfig> joints;
};

// Parses an already-loaded JSON document into an ArmConfig. Throws
// std::runtime_error with a specific message (which joint, what's wrong) on
// any missing or malformed field - fail loudly on a bad config, don't
// guess a default for something safety-relevant like a torque limit.
ArmConfig parse_arm_config(const nlohmann::json &document);

// Reads and parses an arm config file from disk. Throws std::runtime_error
// if the file can't be opened, in addition to parse_arm_config()'s own
// validation errors.
ArmConfig load_arm_config(const std::filesystem::path &path);

// Converts the geometry portion of an ArmConfig into the ArmModel the
// kinematics/statics layers operate on.
ArmModel to_arm_model(const ArmConfig &config);

// Converts the mass portion of an ArmConfig into the LinkMass list
// static_joint_torques() expects. Each mass sits at the same center of
// mass as to_link_inertials() gives it, so static_joint_torques() and
// inverse_dynamics() at rest are the same numbers for the same config.
std::vector<LinkMass> to_link_masses(const ArmConfig &config);

// Converts the inertial portion of an ArmConfig into the LinkInertial
// list the Phase 2 dynamics engine expects.
std::vector<LinkInertial> to_link_inertials(const ArmConfig &config);

// The same arm as a warehouse (industrial) arm: style "industrial", named
// "Warehouse arm", every joint free over -170..170 degrees (no human
// joint's travel) and left unnamed - the joints are numbered. Geometry,
// masses and torque limits are unchanged. Already industrial: unchanged.
ArmConfig to_warehouse_arm(ArmConfig config);

// Serializes an ArmConfig back to JSON, in the exact schema
// parse_arm_config() reads - a round trip through parse_arm_config(to_json(c))
// reproduces c exactly (verified in arm_config_test.cpp). Always writes
// explicit "center_of_mass"/"inertia" fields, even when they match the
// rod() default, rather than detecting and omitting the default case -
// simpler, and it guarantees the round trip without needing to re-derive
// and compare against rod() here too.
nlohmann::json to_json(const ArmConfig &config);

// Writes to_json(config) to a file (pretty-printed). Throws
// std::runtime_error if the file can't be opened for writing - the
// Phase 4 stretch goal this exists for ("save/load arm configurations
// directly from the UI") needs a save that fails loudly, not silently,
// if e.g. the path isn't writable.
void save_arm_config(const ArmConfig &config, const std::filesystem::path &path);

} // namespace robotarm
