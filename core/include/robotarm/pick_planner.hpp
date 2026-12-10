#pragma once

#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "robotarm/arm_config.hpp"
#include "robotarm/time_optimal.hpp"

namespace robotarm {

// Planning for "walk the hand to an object and grasp it" with a humanoid
// whose arm moves in one vertical plane (the arm the rest of this project
// analyzes), mounted on a body that can do two more things:
//
//   * turn at the waist (yaw about the vertical axis), and
//   * raise/lower the whole torso on its lift column (shoulder height).
//
// Why those two and not, say, a shoulder that swings sideways: neither
// one changes the gravity torque at any arm joint. Turning about the
// gravity axis keeps the arm's plane vertical, and lifting is a pure
// translation - so every torque/safety number the analyzer shows stays
// exact while the body holds still. While it moves, shoulder_motion()
// below gives Dynamic mode the loads the moving torso adds.
//
// World frame used here (the 3D view's): +Y up, the floor at y = 0, the
// waist axis through the origin. At yaw 0 the torso faces +X and the
// right shoulder sits at +Z (the robot's right). The arm's own plane is
// the torso's x-y plane shifted to z = shoulder_lateral.
//
// The hand grasps from the side in the shipped config: palm facing the
// body's midline (torso -Z), fingers along the hand link, thumb up. So a
// grasped object's center sits `palmar_offset` meters toward -Z of the
// arm's plane and `forward_offset` meters along the hand past the arm's
// end-effector point.

struct BodyGeometry {
  double shoulder_lateral = 0.20; // m, shoulder joint's distance from the waist axis
  double hip_to_shoulder = 0.45;  // m, hip joint to shoulder joint along the torso
  double min_hip_height = 0.25;   // m above the floor, lift fully down
  double max_hip_height = 0.95;   // m, lift fully up
  double max_hip_bend_degrees = 75.0;
  double min_yaw_degrees = -160.0;
  double max_yaw_degrees = 160.0;
  double min_forward_reach = 0.16; // m, the hand can't work closer to the body's axis than this
};

// Where the body + arm are: waist yaw (rad, about +Y), hip height (m),
// hip bend (rad, positive = leaning forward), and the arm's own joint
// values (radians, relative to the torso - same convention as ArmModel).
struct BodyPose {
  double yaw = 0.0;
  double hip_height = 0.8;
  double hip_bend = 0.0;
  std::vector<double> arm;
  // rad, the hand turned about its own long axis (the forearm's twist):
  // 0 = thumb up, palm toward the body; + turns the palm up, - down. Not
  // part of the planar arm - it moves no mass in the arm's plane - so the
  // planners leave it as they find it (plan_grasp's poses: 0).
  double hand_roll = 0.0;
};

// Shoulder position in the arm's plane (x forward from the waist axis,
// y up from the floor) for a given hip height and bend.
Eigen::Vector2d shoulder_in_plane(const BodyGeometry &body, double hip_height, double hip_bend);

// How fast the body's own degrees of freedom are changing (or their
// accelerations): waist yaw (rad/s), hip height (m/s), hip bend (rad/s).
struct BodyRates {
  double yaw = 0.0;
  double hip_height = 0.0;
  double hip_bend = 0.0;
};

// The motion of an arm's base - its shoulder mount - caused by the body
// moving: the waist turning, the lift raising, the hip leaning (by
// hip_bend, at the given rates and accelerations). Expressed in the arm's
// own base frame, the frame its joint angles and ArmController's gravity
// use (the torso's x-y plane turned by +hip_bend), ready for
// inverse_dynamics(). `shoulder_lateral` is that shoulder's signed offset
// along the torso's z (+ for the right arm); `mirrored` reflects the
// result into a mirrored (left) arm's frame, z -> -z.
BaseMotion shoulder_motion(const BodyGeometry &body, double hip_bend, const BodyRates &velocity,
                           const BodyRates &acceleration, double shoulder_lateral, bool mirrored = false);

struct GraspTarget {
  Eigen::Vector3d grip_point = Eigen::Vector3d::Zero(); // world, where the object's grip center must end up
  double palmar_offset = 0.04;  // m, object center's distance out of the arm plane, toward the palm
  double forward_offset = 0.0;  // m, object center past the arm's end-effector point, along the hand
  double mass = 0.0;            // kg, checked against the joints' torque limits while held
  // Upright objects (bottles, cans, a standing dumbbell) must be held with
  // the hand level - thumb straight up - or they'd tip in the hand. A ball
  // doesn't care, so the planner may tilt the hand to reach it.
  bool keep_hand_level = true;
  // Explicit world hand angles to try (radians, 0 = level, -pi/2 = pointing
  // straight down), most preferred first. Overrides keep_hand_level when
  // non-empty - e.g. a parallel gripper can take an upright object either
  // from above or from the side.
  std::vector<double> hand_angles;
};

struct PickPlan {
  bool ok = false;
  std::string reason; // human-readable, set whenever ok is false
  BodyPose pose;
  double hand_angle = 0.0;      // rad, the hand link's direction in the world (0 = level)
  double peak_load_ratio = 0.0; // max |torque| / limit over the arm joints, holding `mass` still
};

// Closed-form inverse kinematics for a planar three-revolute arm with the
// hand's direction specified as well as its position.
//
// Why closed form: three planar joints have exactly three degrees of
// freedom and "tip at (x, y) pointing at angle phi" is exactly three
// constraints, so there's no redundancy to resolve iteratively. Walk back
// from the tip along the hand by a3 to get the wrist point W; the first
// two links must reach W, which is the classic two-link problem (law of
// cosines gives the elbow, two atan2s the shoulder); the wrist then takes
// whatever angle is left over so the three angles sum to phi.
//
// a1..a3 are the link lengths; theta_offsets are the joints' fixed DH
// theta offsets (subtracted out so the returned values are joint values,
// not absolute angles). Returns zero, one or two solutions (elbow one way
// or the other), unfiltered by joint limits.
std::vector<std::vector<double>> planar_3r_ik(double a1, double a2, double a3, const Eigen::Vector2d &tip,
                                              double phi, const std::vector<double> &theta_offsets = {0, 0, 0});

// The waist yaw that puts a world point `point` (only its x/z matter) at
// lateral offset `plane_offset` from the waist axis, measured in the
// torso's own frame (torso z). Also returns, via `forward`, that point's
// distance in front of the waist along the torso's x. Empty if the point
// is closer to the waist axis than |plane_offset| (inside the body).
std::optional<double> yaw_to_place_point_in_plane(const Eigen::Vector3d &point, double plane_offset, double &forward);

// True if `config` is exactly three revolute joints, all in one plane
// (alpha = 0, d = 0) - the case with a closed-form solution.
bool is_planar_3r(const ArmConfig &config);

// True if every joint is revolute and in one plane, any number of joints -
// the arms plan_grasp() handles (three joints in closed form, others with
// solve_planar_ik()).
bool is_planar_revolute(const ArmConfig &config);

// A move along the straight line from `from` to `to` - every degree of
// freedom, body and arm, in proportion, as queued moves go - holding
// `payload_mass`: the arm's joint torques at any point s of the way (0 at
// `from`, 1 at `to`) while travelling it at sdot and sddot - the full
// inverse dynamics: the arm's own motion, gravity turned by the lean, and
// what the moving body does to the shoulder (shoulder_motion;
// `shoulder_lateral` and `mirrored` as there). s outside 0..1 extends
// the line. A move with from == to is holding still there.
class StraightMove {
public:
  StraightMove(const ArmConfig &config, const BodyGeometry &body, const BodyPose &from, const BodyPose &to,
               double payload_mass, double shoulder_lateral, bool mirrored = false);

  Eigen::VectorXd torques(double s, double ds, double dds) const;

private:
  ArmModel _arm;
  std::vector<LinkInertial> _links;
  BodyGeometry _body;
  double _mass;
  double _lateral;
  bool _mirrored;
  BodyPose _from;
  BodyPose _to;
};

// The loads of one planned move, start to finish, while holding a
// payload: the worst joint's peak |torque| / limit, which joint, how much
// torque, and when (seconds into the move).
struct MoveLoads {
  double peak_load_ratio = 0.0;
  size_t worst_joint = 0;
  double worst_torque = 0.0;
  double worst_time = 0.0;
};

// Walks a move from `from` to `to` taking `duration` seconds, along the
// minimum-jerk profile TaskController plays queued moves with (every
// degree of freedom, body and arm, eased together), and at `samples`
// instants computes the arm's full inverse dynamics holding
// `payload_mass`: its joints' own speeds and accelerations, gravity turned
// by the hip's lean, and what the moving body does to the shoulder (see
// shoulder_motion; `shoulder_lateral` and `mirrored` as there). A move
// that only checks its end poses misses loads in the middle - a heavy
// object swung through level is heaviest half-way - and the inertia of
// moving it at all.
MoveLoads check_move_loads(const ArmConfig &config, const BodyGeometry &body, const BodyPose &from,
                           const BodyPose &to, double duration, double payload_mass, double shoulder_lateral,
                           bool mirrored = false, int samples = 48);

// The same, for a move played with `timing` (time_optimal_move's) instead
// of the minimum-jerk profile.
MoveLoads check_move_loads(const ArmConfig &config, const BodyGeometry &body, const BodyPose &from,
                           const BodyPose &to, const PathTiming &timing, double payload_mass,
                           double shoulder_lateral, bool mirrored = false, int samples = 400);

// How fast each degree of freedom may go, and how hard it may speed up or
// slow down: the body's (waist yaw rad/s, lift m/s, hip bend rad/s), every
// arm joint's, and the hand's roll. The defaults are this robot's - what
// the app moves it with and the work-cycle analysis plans with.
struct MotionLimits {
  BodyRates body_speed{1.8, 0.45, 1.2};       // ~100 deg/s, 0.45 m/s, ~70 deg/s
  BodyRates body_acceleration{6.0, 2.0, 5.0}; // rad/s^2, m/s^2, rad/s^2
  double joint_speed = 2.6;                   // rad/s (~150 deg/s)
  double joint_acceleration = 10.0;           // rad/s^2
  double roll_speed = 3.5;                    // rad/s (~200 deg/s), a forearm twisting
  double roll_acceleration = 20.0;            // rad/s^2
  // How fast each may change its acceleration (jerk) - full acceleration
  // in 50 ms. Only jerk_limited_* moves keep to it; 0 = no limit.
  BodyRates body_jerk{120.0, 40.0, 100.0}; // rad/s^3, m/s^3, rad/s^3
  double joint_jerk = 200.0;               // rad/s^3
  double roll_jerk = 400.0;                // rad/s^3
};

// A move's fastest timing, or why there is none.
struct TimedMove {
  bool ok = false;
  PathTiming timing; // s(t) from 0 (`from`) to 1 (`to`) - see time_optimal.hpp
  // ok: the move's loads along that timing. !ok: the worst joint's load
  // holding still somewhere on the way - what makes it impossible.
  MoveLoads loads;
  // How long the time-optimal timing takes - the same as the timing's
  // duration, unless jerk-limited (then the smoothing's cost is the
  // difference).
  double time_optimal_seconds = 0.0;
};

// The fastest way to make a move from `from` to `to` - every degree of
// freedom, body and arm, along the same straight line between them, as
// queued moves go - holding `payload_mass`, that never takes any arm joint
// past `load_limit` of its torque limit, nor any degree of freedom past its
// `limits`, at any instant.
//
// Time-optimal path parameterization (time_optimal_timing): along the
// line, the full inverse dynamics - the arm's own motion, gravity turned
// by the lean, what the moving body does to the shoulder - is exactly
// A(s)*sddot + B(s)*sdot^2 + C(s) (accelerations enter linearly,
// velocities as products), so three inverse-dynamics calls per grid point
// give each joint's row: C at rest, A per unit sddot, B per unit sdot^2.
// The result speeds up as hard as the most loaded joint allows and brakes
// as late as it can - a light object moves at the speed limits, a heavy
// one only as fast as the joints can carry it - instead of trying a few
// fixed slow-downs of one profile.
TimedMove time_optimal_move(const ArmConfig &config, const BodyGeometry &body, const BodyPose &from,
                            const BodyPose &to, double payload_mass, double shoulder_lateral,
                            const MotionLimits &limits, double load_limit, bool mirrored = false,
                            int segments = 100);

// time_optimal_move with every degree of freedom also within its jerk
// limit (see jerk_limited_path) - how the robot's moves are played.
TimedMove jerk_limited_move(const ArmConfig &config, const BodyGeometry &body, const BodyPose &from,
                            const BodyPose &to, double payload_mass, double shoulder_lateral,
                            const MotionLimits &limits, double load_limit, bool mirrored = false,
                            int segments = 100);

// The most of any joint's torque limit a planned pose may use holding
// still. The rest is headroom: for the loads of moving there (inertia,
// the body's motion - see check_move_loads), and for what the model
// doesn't know exactly (the real object's mass, where it sits in the hand,
// friction). A plan that needs a joint at 99 % at rest would overload it
// the moment it moved.
constexpr double kPlanningLoadLimit = 0.8;

// Finds a body pose that puts the hand around `target`.
//
// Searches hip heights across the lift's range, hip bends from upright to
// max_hip_bend_degrees (and, for objects that don't need a level hand, a
// fan of hand angles), keeps the solutions that respect every joint's
// travel and keep the arm off the floor, and picks the one that loads the
// joints least while holding target.mass - with small preferences for
// standing upright and not moving the lift far from `current_hip_height`.
// A pose counts as overloaded past kPlanningLoadLimit of a joint's limit.
// If nothing is reachable, or everything reachable is overloaded, ok is
// false and `reason` says which ("out of reach", "too heavy - Shoulder
// would need 112 N*m (plans keep it under 72, 80 % of its 90 limit)").
PickPlan plan_grasp(const ArmConfig &config, const BodyGeometry &body, const GraspTarget &target,
                    double current_hip_height,
                    const Eigen::Vector3d &gravity = Eigen::Vector3d(0.0, -9.81, 0.0));

// Where to put the body and arm so the arm's end-effector point reaches a
// world point - what dragging the hand around with the mouse asks for.
//
// Unlike plan_grasp() this isn't looking for the least-loaded pose, it's
// looking for the SMALLEST CHANGE from `current`, so the robot follows the
// cursor smoothly instead of jumping between equally valid poses: first it
// tries only turning the waist and moving the arm (the common case, one
// warm-started IK solve); only if the arm can't get there does it also
// sweep the lift and the hip lean, scoring each solution by how far every
// joint would have to move.
//
// The hand's direction is left free unless `hand_angle` is given: then the
// hand also points that way (radians in the arm's plane, like
// plan_grasp's hand angles: 0 = level and forward, + = tipped up) - the
// webcam copies the tilt of a person's hand with it. Position comes first:
// a direction the wrist can't make there is matched as closely as it
// allows, never at the cost of missing the point.
//
// If nothing reaches the point exactly, ok is false and `pose` is the
// closest approach found (still a valid pose - the hand just stops short).
PickPlan plan_reach(const ArmConfig &config, const BodyGeometry &body, const Eigen::Vector3d &point,
                    const BodyPose &current, const double *hand_angle = nullptr);

// Where to put the arm's joints alone so its end-effector point gets as
// close as it can to `point`, the body (waist, lift, lean, the hand's roll)
// staying exactly as in `current` - for the second arm while the first one
// steers the body. Only the part of the point in the arm's plane can be
// reached (sideways needs the waist); `hand_angle` as in plan_reach. ok is
// true if the point itself was reached.
PickPlan plan_arm_reach(const ArmConfig &config, const BodyGeometry &body, const Eigen::Vector3d &point,
                        const BodyPose &current, const double *hand_angle = nullptr);

// The left arm. Everything here plans the RIGHT arm; the robot is
// mirror-symmetric about the world's x-y plane (the waist axis lies in
// it), so the left arm is the right arm of the mirrored robot: a left-arm
// problem becomes a right-arm one by mirroring its points (z -> -z) and
// its pose (the waist turned the other way; lift, lean, the arm's joints
// and the hand's roll - + palm up - unchanged), and the answer comes back
// mirrored the same way. Both are their own inverse.
Eigen::Vector3d mirrored(const Eigen::Vector3d &point);
BodyPose mirrored(const BodyPose &pose);

// The forward counterpart of plan_grasp: where a grasped object's grip
// center is in the world for this body pose - `forward_offset` past the
// arm's end-effector point along the hand, `palmar_offset` out from the
// palm (out of the arm's plane toward the body, turned by the pose's
// hand_roll). Used to find what the hand is touching when it
// closes (webcam control), and to check plan_grasp.
Eigen::Vector3d grip_point_in_world(const ArmConfig &config, const BodyGeometry &body, const BodyPose &pose,
                                    double palmar_offset, double forward_offset);

} // namespace robotarm
