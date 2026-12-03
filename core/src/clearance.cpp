#include "robotarm/clearance.hpp"

#include <algorithm>
#include <cmath>

#include "robotarm/units.hpp"

namespace robotarm {

namespace {

constexpr double kStep = 0.01; // m between the points checked along a capsule

// Keeps the smaller gap.
void note(Clearance &clearance, double gap, const std::string &what, const std::string &obstacle, double s) {
  if (gap < clearance.gap) {
    clearance = {gap, what, obstacle, s};
  }
}

// A point (with a radius around it) against the floor and every obstacle.
void check_point(const Eigen::Vector3d &point, double radius, const std::vector<Obstacle> &obstacles,
                 const std::string &what, double s, Clearance &clearance) {
  note(clearance, point.y() - radius, what, "the floor", s);
  for (const Obstacle &obstacle : obstacles) {
    note(clearance, distance_to_box(point, obstacle) - radius, what, obstacle.name, s);
  }
}

void check_capsule(const Eigen::Vector3d &a, const Eigen::Vector3d &b, double radius,
                   const std::vector<Obstacle> &obstacles, const std::string &what, double s, Clearance &clearance) {
  const int steps = std::max(1, static_cast<int>(std::ceil((b - a).norm() / kStep)));
  for (int i = 0; i <= steps; i++) {
    check_point(a + (b - a) * (static_cast<double>(i) / steps), radius, obstacles, what, s, clearance);
  }
}

} // namespace

double distance_to_box(const Eigen::Vector3d &point, const Obstacle &box) {
  const Eigen::Vector3d outside = (box.min - point).cwiseMax(point - box.max).cwiseMax(0.0);
  return outside.norm();
}

PathClearance path_clearance(const ArmConfig &config, const BodyGeometry &body, const MovePath &path,
                             const std::vector<Obstacle> &obstacles, const CarriedPart *part, const ArmShape &shape,
                             int samples) {
  const ArmModel arm = to_arm_model(config);
  PathClearance result;
  for (int k = 0; k <= samples; k++) {
    const double s = static_cast<double>(k) / samples;
    const BodyPose pose = path.at(s).pose;

    // The arm in the waist's vertical plane (x forward, y up), then turned
    // into the world - as grip_point_in_world.
    const Eigen::Vector2d shoulder = shoulder_in_plane(body, pose.hip_height, pose.hip_bend);
    const double c = std::cos(pose.yaw);
    const double sn = std::sin(pose.yaw);
    auto world = [&](const Eigen::Vector2d &in_plane) {
      const Eigen::Vector2d p = shoulder + in_plane;
      return Eigen::Vector3d(p.x() * c + body.shoulder_lateral * sn, p.y(), -p.x() * sn + body.shoulder_lateral * c);
    };
    std::vector<double> q_world = pose.arm;
    if (!q_world.empty()) {
      q_world[0] -= pose.hip_bend;
    }
    const std::vector<Eigen::Matrix4d> frames = arm.forward_kinematics(q_world);
    Eigen::Vector3d joint = world(Eigen::Vector2d::Zero());
    for (size_t i = 0; i < frames.size(); i++) {
      const Eigen::Vector3d next = world(Eigen::Vector2d(frames[i](0, 3), frames[i](1, 3)));
      const std::string &name = config.joints[i].name;
      check_capsule(joint, next, shape.link_radius, obstacles,
                    "link " + std::to_string(i + 1) + (name.empty() ? "" : " (" + name + ")"), s, result.arm);
      joint = next;
    }

    // The gripper, along the hand to its fingertips.
    const Eigen::Matrix4d &tip = frames.back();
    const Eigen::Vector2d flange(tip(0, 3), tip(1, 3));
    const Eigen::Vector2d along = Eigen::Vector2d(tip(0, 0), tip(1, 0)).normalized();
    const Eigen::Vector2d grip = flange + shape.gripper_reach * along;
    check_capsule(world(flange), world(grip + shape.finger_length * along), shape.gripper_radius, obstacles,
                  "the gripper", s, result.arm);

    if (part != nullptr) {
      // Upright under the grip point: its bottom and top rims.
      const Eigen::Vector3d center = world(grip);
      const double rim = part->width / std::sqrt(2.0);
      for (const double height : {-part->grip_height, part->height - part->grip_height}) {
        check_point(center + Eigen::Vector3d(0.0, height, 0.0), 0.0, obstacles, "the part", s, result.part);
        for (int i = 0; i < 8; i++) {
          const double angle = 2.0 * kPi * i / 8.0;
          const Eigen::Vector3d point = center + Eigen::Vector3d(rim * std::cos(angle), height, rim * std::sin(angle));
          check_point(point, 0.0, obstacles, "the part", s, result.part);
        }
      }
    }
  }
  return result;
}

} // namespace robotarm
