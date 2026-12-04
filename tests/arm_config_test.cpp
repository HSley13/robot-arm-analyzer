// Verifies the JSON arm config loader: parsing a valid config, converting
// degrees to radians at the exact boundary, converting to ArmModel/LinkMass
// and getting physics identical to a hand-built arm (the whole point of a
// config loader is that it must not silently change the numbers), loading
// an actual file from disk, and failing loudly - not silently guessing -
// on malformed input.
#include <filesystem>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include "robotarm/arm_config.hpp"
#include "robotarm/dynamics.hpp"
#include "robotarm/statics.hpp"

using robotarm::ArmConfig;
using robotarm::ArmModel;
using robotarm::DHParameter;
using robotarm::inverse_dynamics;
using robotarm::LinkInertial;
using robotarm::LinkMass;
using robotarm::load_arm_config;
using robotarm::parse_arm_config;
using robotarm::save_arm_config;
using robotarm::static_joint_torques;
using robotarm::to_arm_model;
using robotarm::to_json;
using robotarm::to_link_inertials;
using robotarm::to_link_masses;

namespace {

constexpr double kPi = 3.14159265358979323846;

nlohmann::json two_link_planar_json() {
  return nlohmann::json::parse(R"json({
    "name": "Two-Link Planar Arm (test)",
    "joints": [
      {"type": "revolute", "a": 1.0, "alpha_deg": 0.0, "d": 0.0, "theta_offset_deg": 0.0, "mass": 2.0, "torque_limit": 50.0},
      {"type": "revolute", "a": 0.5, "alpha_deg": 0.0, "d": 0.0, "theta_offset_deg": 0.0, "mass": 1.0, "torque_limit": 25.0}
    ]
  })json");
}

} // namespace

TEST(ArmConfig, ParsesValidConfig) {
  const ArmConfig config = parse_arm_config(two_link_planar_json());

  EXPECT_EQ(config.name, "Two-Link Planar Arm (test)");
  ASSERT_EQ(config.joints.size(), 2u);

  EXPECT_DOUBLE_EQ(config.joints[0].dh.a, 1.0);
  EXPECT_NEAR(config.joints[0].dh.alpha, 0.0, 1e-12);
  EXPECT_DOUBLE_EQ(config.joints[0].mass, 2.0);
  EXPECT_DOUBLE_EQ(config.joints[0].torque_limit, 50.0);

  EXPECT_DOUBLE_EQ(config.joints[1].dh.a, 0.5);
  EXPECT_DOUBLE_EQ(config.joints[1].mass, 1.0);
}

TEST(ArmConfig, DegreesFieldsConvertToRadiansAtTheBoundary) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["alpha_deg"] = 90.0;
  doc["joints"][0]["theta_offset_deg"] = 180.0;

  const ArmConfig config = parse_arm_config(doc);
  EXPECT_NEAR(config.joints[0].dh.alpha, kPi / 2.0, 1e-12);
  EXPECT_NEAR(config.joints[0].dh.theta, kPi, 1e-12);
}

TEST(ArmConfig, ConversionMatchesHandBuiltArmExactly) {
  const ArmConfig config = parse_arm_config(two_link_planar_json());
  const ArmModel arm = to_arm_model(config);
  const std::vector<LinkMass> links = to_link_masses(config);

  const std::vector<double> theta = {30.0 * kPi / 180.0, 45.0 * kPi / 180.0};
  const double payload = 0.5;
  const Eigen::Vector3d gravity_down_y(0.0, -9.81, 0.0);

  const Eigen::VectorXd tau_from_config = static_joint_torques(arm, theta, links, payload, gravity_down_y);

  const ArmModel hand_built_arm({DHParameter(1.0), DHParameter(0.5)});
  // No center_of_mass in the config: each link is a uniform rod, its
  // weight halfway back along it.
  const std::vector<LinkMass> hand_built_links = {LinkMass(2.0, Eigen::Vector3d(-0.5, 0.0, 0.0)),
                                                  LinkMass(1.0, Eigen::Vector3d(-0.25, 0.0, 0.0))};
  const Eigen::VectorXd tau_hand_built =
      static_joint_torques(hand_built_arm, theta, hand_built_links, payload, gravity_down_y);

  ASSERT_EQ(tau_from_config.size(), tau_hand_built.size());
  EXPECT_NEAR(tau_from_config(0), tau_hand_built(0), 1e-12);
  EXPECT_NEAR(tau_from_config(1), tau_hand_built(1), 1e-12);
}

TEST(ArmConfig, LoadsFromFile) {
#ifndef PROJECT_ROOT_DIR
#error "PROJECT_ROOT_DIR must be defined by the build"
#endif
  const ArmConfig config = load_arm_config(std::string(PROJECT_ROOT_DIR) + "/tests/fixtures/two_link_planar.json");
  ASSERT_EQ(config.joints.size(), 2u);
  EXPECT_DOUBLE_EQ(config.joints[0].dh.a, 1.0);
  EXPECT_DOUBLE_EQ(config.joints[1].torque_limit, 25.0);
}

TEST(ArmConfig, LoadsHumanoidArmConfigAllRevolutePlanar) {
  // config/humanoid_arm.json: the shoulder/elbow/wrist humanoid arm the app
  // loads by default - all-revolute, all alpha=0 (planar, same gravity
  // convention as the two-link fixture), with named joints and human-like
  // travel limits.
  const ArmConfig config = load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json");
  ASSERT_EQ(config.joints.size(), 3u);
  for (const auto &joint : config.joints) {
    EXPECT_EQ(joint.dh.type, robotarm::JointType::Revolute);
    EXPECT_NEAR(joint.dh.alpha, 0.0, 1e-12);
    EXPECT_LT(joint.min_degrees, joint.max_degrees);
  }
  EXPECT_EQ(config.joints[0].name, "Shoulder");
  EXPECT_EQ(config.joints[1].name, "Elbow");
  EXPECT_EQ(config.joints[2].name, "Wrist");
  // An elbow only flexes one way.
  EXPECT_DOUBLE_EQ(config.joints[1].min_degrees, 0.0);
  EXPECT_GT(config.joints[1].max_degrees, 90.0);
}

TEST(ArmConfig, LoadsThreeDofConfigWithPrismaticJoint) {
  const ArmConfig config =
      load_arm_config(std::string(PROJECT_ROOT_DIR) + "/tests/fixtures/three_dof_with_prismatic.json");
  ASSERT_EQ(config.joints.size(), 3u);
  EXPECT_NEAR(config.joints[0].dh.alpha, -kPi / 2.0, 1e-12);
  EXPECT_EQ(config.joints[2].dh.type, robotarm::JointType::Prismatic);
}

TEST(ArmConfig, MissingTorqueLimitThrows) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0].erase("torque_limit");
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, UnknownJointTypeThrows) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["type"] = "rotary";
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, EmptyJointsArrayThrows) {
  nlohmann::json doc;
  doc["joints"] = nlohmann::json::array();
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, NegativeMassThrows) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["mass"] = -1.0;
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, NonPositiveTorqueLimitThrows) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["torque_limit"] = 0.0;
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, LoadingMissingFileThrows) {
  EXPECT_THROW(load_arm_config("/nonexistent/path/does_not_exist.json"), std::runtime_error);
}

TEST(ArmConfig, DefaultsToRodInertialWhenOmitted) {
  const ArmConfig config = parse_arm_config(two_link_planar_json());
  const std::vector<LinkInertial> links = to_link_inertials(config);

  ASSERT_EQ(links.size(), 2u);
  const LinkInertial expected_link0 = LinkInertial::rod(2.0, 1.0);
  EXPECT_DOUBLE_EQ(links[0].mass, expected_link0.mass);
  EXPECT_NEAR(links[0].center_of_mass.x(), expected_link0.center_of_mass.x(), 1e-12);
  EXPECT_NEAR(links[0].inertia(1, 1), expected_link0.inertia(1, 1), 1e-12);
}

TEST(ArmConfig, UsesExplicitInertialDataWhenGiven) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["center_of_mass"] = {-0.3, 0.1, 0.0};
  doc["joints"][0]["inertia"] = {0.01, 0.02, 0.03, 0.0, 0.0, 0.0};

  const ArmConfig config = parse_arm_config(doc);
  const std::vector<LinkInertial> links = to_link_inertials(config);

  EXPECT_NEAR(links[0].center_of_mass.x(), -0.3, 1e-12);
  EXPECT_NEAR(links[0].center_of_mass.y(), 0.1, 1e-12);
  EXPECT_NEAR(links[0].inertia(0, 0), 0.01, 1e-12);
  EXPECT_NEAR(links[0].inertia(1, 1), 0.02, 1e-12);
  EXPECT_NEAR(links[0].inertia(2, 2), 0.03, 1e-12);
}

TEST(ArmConfig, CenterOfMassWithoutInertiaThrows) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["center_of_mass"] = {-0.3, 0.0, 0.0};
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, InertiaWithoutCenterOfMassThrows) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["inertia"] = {0.01, 0.02, 0.03, 0.0, 0.0, 0.0};
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, RoundTripThroughJsonReproducesTheOriginalConfigExactly) {
  // Use a config with non-default inertial data and non-zero d/theta_offset
  // so the round trip actually exercises every field, not just the ones
  // that happen to equal their defaults.
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["d"] = 0.2;
  doc["joints"][0]["theta_offset_deg"] = 15.0;
  doc["joints"][0]["center_of_mass"] = {-0.3, 0.1, 0.05};
  doc["joints"][0]["inertia"] = {0.01, 0.02, 0.03, 0.001, 0.002, 0.003};

  const ArmConfig original = parse_arm_config(doc);
  const ArmConfig reloaded = parse_arm_config(to_json(original));

  EXPECT_EQ(reloaded.name, original.name);
  ASSERT_EQ(reloaded.joints.size(), original.joints.size());

  for (size_t i = 0; i < original.joints.size(); i++) {
    const auto &a = original.joints[i];
    const auto &b = reloaded.joints[i];

    EXPECT_EQ(b.dh.type, a.dh.type) << "joint " << i;
    EXPECT_DOUBLE_EQ(b.dh.a, a.dh.a) << "joint " << i;
    EXPECT_NEAR(b.dh.alpha, a.dh.alpha, 1e-12) << "joint " << i;
    EXPECT_DOUBLE_EQ(b.dh.d, a.dh.d) << "joint " << i;
    EXPECT_NEAR(b.dh.theta, a.dh.theta, 1e-12) << "joint " << i;
    EXPECT_DOUBLE_EQ(b.mass, a.mass) << "joint " << i;
    EXPECT_DOUBLE_EQ(b.torque_limit, a.torque_limit) << "joint " << i;

    EXPECT_NEAR(b.inertial.center_of_mass.x(), a.inertial.center_of_mass.x(), 1e-12) << "joint " << i;
    EXPECT_NEAR(b.inertial.center_of_mass.y(), a.inertial.center_of_mass.y(), 1e-12) << "joint " << i;
    EXPECT_NEAR(b.inertial.center_of_mass.z(), a.inertial.center_of_mass.z(), 1e-12) << "joint " << i;
    for (int row = 0; row < 3; row++) {
      for (int col = 0; col < 3; col++) {
        EXPECT_NEAR(b.inertial.inertia(row, col), a.inertial.inertia(row, col), 1e-12)
            << "joint " << i << " inertia(" << row << "," << col << ")";
      }
    }
  }
}

TEST(ArmConfig, SaveThenLoadRoundTripsThroughAnActualFile) {
  const ArmConfig original = parse_arm_config(two_link_planar_json());
  const std::filesystem::path path =
      std::filesystem::temp_directory_path() / "robotarm_arm_config_roundtrip_test.json";

  save_arm_config(original, path);
  const ArmConfig reloaded = load_arm_config(path);
  std::filesystem::remove(path);

  EXPECT_EQ(reloaded.name, original.name);
  ASSERT_EQ(reloaded.joints.size(), original.joints.size());
  EXPECT_DOUBLE_EQ(reloaded.joints[0].dh.a, original.joints[0].dh.a);
  EXPECT_DOUBLE_EQ(reloaded.joints[1].torque_limit, original.joints[1].torque_limit);
}

TEST(ArmConfig, SavingToAnUnwritablePathThrows) {
  const ArmConfig config = parse_arm_config(two_link_planar_json());
  EXPECT_THROW(save_arm_config(config, "/nonexistent/directory/does_not_exist.json"), std::runtime_error);
}

TEST(ArmConfig, NameAndLimitsDefaultWhenAbsent) {
  const ArmConfig config = parse_arm_config(two_link_planar_json());
  EXPECT_TRUE(config.joints[0].name.empty());
  EXPECT_DOUBLE_EQ(config.joints[0].min_degrees, -180.0);
  EXPECT_DOUBLE_EQ(config.joints[0].max_degrees, 180.0);
}

TEST(ArmConfig, ParsesNameAndLimits) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][1]["name"] = "Elbow";
  doc["joints"][1]["min_deg"] = 0.0;
  doc["joints"][1]["max_deg"] = 145.0;
  const ArmConfig config = parse_arm_config(doc);
  EXPECT_EQ(config.joints[1].name, "Elbow");
  EXPECT_DOUBLE_EQ(config.joints[1].min_degrees, 0.0);
  EXPECT_DOUBLE_EQ(config.joints[1].max_degrees, 145.0);
}

TEST(ArmConfig, RejectsMinAboveMax) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["min_deg"] = 30.0;
  doc["joints"][0]["max_deg"] = -30.0;
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, RejectsNonStringName) {
  nlohmann::json doc = two_link_planar_json();
  doc["joints"][0]["name"] = 7;
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, NameAndLimitsRoundTripThroughJson) {
  const ArmConfig original = load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json");
  const ArmConfig reparsed = parse_arm_config(to_json(original));
  ASSERT_EQ(reparsed.joints.size(), original.joints.size());
  for (size_t i = 0; i < original.joints.size(); i++) {
    EXPECT_EQ(reparsed.joints[i].name, original.joints[i].name);
    EXPECT_DOUBLE_EQ(reparsed.joints[i].min_degrees, original.joints[i].min_degrees);
    EXPECT_DOUBLE_EQ(reparsed.joints[i].max_degrees, original.joints[i].max_degrees);
  }
}

TEST(ArmConfig, StyleIsOptionalAndRoundTrips) {
  EXPECT_TRUE(parse_arm_config(two_link_planar_json()).style.empty());
  const ArmConfig humanoid = load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json");
  EXPECT_EQ(humanoid.style, "humanoid");
  EXPECT_EQ(parse_arm_config(to_json(humanoid)).style, "humanoid");
}

TEST(ArmConfig, RejectsNonStringStyle) {
  nlohmann::json doc = two_link_planar_json();
  doc["style"] = 3;
  EXPECT_THROW(parse_arm_config(doc), std::runtime_error);
}

TEST(ArmConfig, ShippedArmStaticsEqualDynamicsAtRest) {
  // The app's Static and Dynamic modes must agree on a still arm: both
  // place each link's weight at the same center of mass.
  const ArmConfig config = load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json");
  const ArmModel arm = to_arm_model(config);
  const size_t n = config.joints.size();
  const std::vector<double> rest(n, 0.0);
  const Eigen::Vector3d gravity(0.0, -9.81, 0.0);

  for (const std::vector<double> &pose : {std::vector<double>{0.0, 0.0, 0.0}, std::vector<double>{-0.6, 1.2, -0.4},
                                          std::vector<double>{1.0, 0.3, 0.8}}) {
    for (const double payload : {0.0, 4.0}) {
      const Eigen::VectorXd tau_static = static_joint_torques(arm, pose, to_link_masses(config), payload, gravity);
      const Eigen::VectorXd tau_dynamic =
          inverse_dynamics(arm, pose, rest, rest, to_link_inertials(config), payload, gravity);
      ASSERT_EQ(tau_static.size(), tau_dynamic.size());
      for (Eigen::Index i = 0; i < tau_static.size(); i++) {
        EXPECT_NEAR(tau_static(i), tau_dynamic(i), 1e-9);
      }
    }
  }
}

TEST(ArmConfig, AWarehouseArmIsTheSameArmWithNumberedFreeJoints) {
  const ArmConfig humanoid = load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json");
  const ArmConfig warehouse = robotarm::to_warehouse_arm(humanoid);
  EXPECT_EQ(warehouse.style, "industrial");
  ASSERT_EQ(warehouse.joints.size(), humanoid.joints.size());
  for (size_t i = 0; i < warehouse.joints.size(); i++) {
    EXPECT_TRUE(warehouse.joints[i].name.empty());
    EXPECT_DOUBLE_EQ(warehouse.joints[i].min_degrees, -170.0);
    EXPECT_DOUBLE_EQ(warehouse.joints[i].max_degrees, 170.0);
    EXPECT_DOUBLE_EQ(warehouse.joints[i].dh.a, humanoid.joints[i].dh.a);
    EXPECT_DOUBLE_EQ(warehouse.joints[i].mass, humanoid.joints[i].mass);
    EXPECT_DOUBLE_EQ(warehouse.joints[i].torque_limit, humanoid.joints[i].torque_limit);
  }
  EXPECT_EQ(robotarm::to_warehouse_arm(warehouse).name, warehouse.name); // already one: unchanged
}

TEST(ArmConfig, AContinuousRatingIsOptionalRoundTripsAndNeverAboveThePeak) {
  const ArmConfig humanoid = load_arm_config(std::string(PROJECT_ROOT_DIR) + "/config/humanoid_arm.json");
  EXPECT_DOUBLE_EQ(humanoid.joints[0].continuous_rating(), 30.0);
  EXPECT_DOUBLE_EQ(parse_arm_config(to_json(humanoid)).joints[0].continuous_torque, 30.0);

  // Not given: the peak.
  const ArmConfig plain = parse_arm_config(two_link_planar_json());
  EXPECT_DOUBLE_EQ(plain.joints[0].continuous_torque, 0.0);
  EXPECT_DOUBLE_EQ(plain.joints[0].continuous_rating(), plain.joints[0].torque_limit);
  EXPECT_FALSE(to_json(plain)["joints"][0].contains("continuous_torque"));

  // A peak lowered under it (the UI's limit field) caps it.
  ArmConfig lowered = humanoid;
  lowered.joints[0].torque_limit = 20.0;
  EXPECT_DOUBLE_EQ(lowered.joints[0].continuous_rating(), 20.0);

  nlohmann::json above = two_link_planar_json();
  above["joints"][0]["continuous_torque"] = above["joints"][0]["torque_limit"].get<double>() + 1.0;
  EXPECT_THROW(parse_arm_config(above), std::runtime_error);
}
