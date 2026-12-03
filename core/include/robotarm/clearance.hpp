#pragma once

#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "robotarm/arm_config.hpp"
#include "robotarm/move_path.hpp"
#include "robotarm/pick_planner.hpp"

namespace robotarm {

// How close a move comes to hitting something - checked all the way
// along, not just at its ends: a pose can be clear while the move to it
// sweeps the arm, or the part in the gripper, through a table.
//
// The model is deliberately simple and conservative:
//   * each arm link is a capsule (a segment with a radius) from one joint
//     to the next, and the gripper one from the flange to its fingertips;
//   * a carried part is a box hanging from the grip point;
//   * obstacles are boxes (tables, counters, fixtures - from the floor up
//     to their top) and the floor itself.
// Only what's in the world model is checked: not the robot's own body, and
// not the part being approached (the gripper's open fingers straddle it -
// which is what a straight approach is for).

// An axis-aligned box in the world (the 3D view's frame: +Y up).
struct Obstacle {
  std::string name;
  Eigen::Vector3d min = Eigen::Vector3d::Zero();
  Eigen::Vector3d max = Eigen::Vector3d::Zero();
};

// A part held by the gripper: its footprint (width along the hand's
// across-direction and depth across the arm's plane - a square part:
// both the same) and height, and how far above its base it's gripped.
struct CarriedPart {
  double width = 0.0;
  double height = 0.0;
  double grip_height = 0.0;
};

struct ArmShape {
  double link_radius = 0.04;    // m, every arm link's capsule
  double gripper_radius = 0.03; // m, the gripper's (fingers closed in, around the part)
  double gripper_reach = 0.075; // m, the gripper's point past the flange
  double finger_length = 0.02;  // m, the fingertips past that point
};

// The smallest gap found along a move.
struct Clearance {
  double gap = std::numeric_limits<double>::infinity(); // m; negative = overlapping
  std::string what;                                     // "the forearm", "the part"...
  std::string obstacle;                                 // "the fixture", "the floor"
  double s = 0.0;                                       // where along the path
};

// The arm's and the carried part's clearance along a move - apart,
// because they are judged differently: the arm must keep a margin, while a
// part being set down or picked up touches its surface (a gap of 0) at the
// end of the move.
struct PathClearance {
  Clearance arm;  // the links and the gripper
  Clearance part; // the carried part, if any (else an infinite gap)
};

// Sampled at `samples` + 1 points along the path. The arm is the planar
// arm turned by the waist into the world, as grip_point_in_world; a part
// (if `part` isn't null) stays upright under the grip point, its footprint
// taken as the circle around its corners (so it may be turned any way).
PathClearance path_clearance(const ArmConfig &config, const BodyGeometry &body, const MovePath &path,
                             const std::vector<Obstacle> &obstacles, const CarriedPart *part,
                             const ArmShape &shape = {}, int samples = 100);

// The distance from a point to a box (0 inside it).
double distance_to_box(const Eigen::Vector3d &point, const Obstacle &box);

} // namespace robotarm
