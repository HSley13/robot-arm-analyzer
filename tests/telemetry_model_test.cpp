// Verifies what the robot puts on the wire (TelemetryModel): topics under
// the root with the right retain / QoS, alarms raised and cleared at the
// gauges' thresholds with hysteresis, the health in the state message,
// and a cycle's peak and RMS loads.
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <cmath>

#include <gtest/gtest.h>

#include "telemetry_model.hpp"

using robotarm::TelemetryMessage;
using robotarm::TelemetryModel;

namespace {

QJsonObject json(const TelemetryMessage &message) { return QJsonDocument::fromJson(message.payload).object(); }

// A three-joint arm rated 90 / 45 / 12 N*m, the warehouse arm's.
TelemetryModel model() {
  TelemetryModel telemetry(QStringLiteral("factory/cell1/robot1"));
  telemetry.setArm(QStringLiteral("Warehouse arm"), {QString(), QString(), QString()}, {90.0, 45.0, 12.0});
  return telemetry;
}

// Joint 2 at `ratio` of its rating, the others idle.
QList<TelemetryMessage> elbowAt(TelemetryModel &telemetry, double ratio, double dt = 0.01) {
  return telemetry.sample(1000, {0.0, 0.0, 0.0}, {0.0, 45.0 * ratio, 0.0}, 2.0, true, dt);
}

} // namespace

TEST(Telemetry, EveryMessageLivesUnderTheRootWithItsDelivery) {
  const TelemetryModel telemetry = model();
  const TelemetryMessage info = telemetry.info(1);
  EXPECT_EQ(info.topic, QString("factory/cell1/robot1/info"));
  EXPECT_TRUE(info.retain);
  const TelemetryMessage joints = telemetry.joints(1);
  EXPECT_EQ(joints.topic, QString("factory/cell1/robot1/joints"));
  EXPECT_FALSE(joints.retain); // a stream: only the latest matters, and it comes 10 times a second
  EXPECT_EQ(joints.qos, 0);
  EXPECT_EQ(telemetry.state(1).topic, QString("factory/cell1/robot1/state"));
  EXPECT_TRUE(telemetry.state(1).retain);

  // The last will, published by the broker if the app drops off.
  const TelemetryMessage will = telemetry.offline();
  EXPECT_EQ(will.topic, telemetry.state(1).topic);
  EXPECT_TRUE(will.retain);
  EXPECT_EQ(json(will)["state"].toString(), QString("OFFLINE"));

  // Unnamed joints are numbered, with their ratings.
  const QJsonArray described = json(info)["joints"].toArray();
  ASSERT_EQ(described.size(), 3);
  EXPECT_EQ(described[1].toObject()["joint"].toString(), QString("Joint 2"));
  EXPECT_DOUBLE_EQ(described[1].toObject()["rated_nm"].toDouble(), 45.0);
}

TEST(Telemetry, AReadingReportsEveryJointsLoad) {
  TelemetryModel telemetry = model();
  telemetry.sample(5, {10.0, 20.0, -30.0}, {-45.0, 9.0, 0.6}, 2.0, true, 0.01);
  const QJsonObject reading = json(telemetry.joints(5));
  EXPECT_EQ(reading["mode"].toString(), QString("dynamic"));
  EXPECT_DOUBLE_EQ(reading["payload_kg"].toDouble(), 2.0);
  const QJsonObject shoulder = reading["joints"].toArray()[0].toObject();
  EXPECT_DOUBLE_EQ(shoulder["torque_nm"].toDouble(), -45.0);
  EXPECT_DOUBLE_EQ(shoulder["load_pct"].toDouble(), 50.0); // |torque| against its rating
  EXPECT_DOUBLE_EQ(shoulder["angle_deg"].toDouble(), 10.0);
  EXPECT_EQ(shoulder["level"].toString(), QString("OK"));

  // Numbers go out as people write them, not with binary rounding noise.
  telemetry.sample(6, {0.0, 0.0, 0.0}, {32.3, 0.0, 0.0}, 2.0, true, 0.01);
  EXPECT_TRUE(telemetry.joints(6).payload.contains("\"torque_nm\":32.3}")) << telemetry.joints(6).payload.toStdString();
}

TEST(Telemetry, AlarmsFollowTheGaugesWithoutChattering) {
  TelemetryModel telemetry = model();
  EXPECT_TRUE(elbowAt(telemetry, 0.50).isEmpty());

  // 60 %: a warning, and the health turns WARNING (a state message).
  QList<TelemetryMessage> raised = elbowAt(telemetry, 0.61);
  ASSERT_EQ(raised.size(), 2);
  EXPECT_EQ(raised[0].topic, QString("factory/cell1/robot1/alarm"));
  EXPECT_EQ(json(raised[0])["level"].toString(), QString("WARNING"));
  EXPECT_EQ(json(raised[0])["joint"].toString(), QString("Joint 2"));
  EXPECT_FALSE(raised[0].retain);
  EXPECT_EQ(raised[0].qos, 1); // an alarm must arrive
  EXPECT_EQ(json(raised[1])["health"].toString(), QString("WARNING"));

  // Hovering just under the threshold: no new alarm.
  EXPECT_TRUE(elbowAt(telemetry, 0.59).isEmpty());
  EXPECT_TRUE(elbowAt(telemetry, 0.61).isEmpty());

  // 90 %: a fault.
  raised = elbowAt(telemetry, 0.92);
  ASSERT_FALSE(raised.isEmpty());
  EXPECT_EQ(json(raised[0])["level"].toString(), QString("FAULT"));
  EXPECT_EQ(json(raised[0])["from"].toString(), QString("WARNING"));
  EXPECT_EQ(telemetry.health(), QString("FAULT"));

  // Well under again: cleared, healthy.
  raised = elbowAt(telemetry, 0.30);
  ASSERT_FALSE(raised.isEmpty());
  EXPECT_EQ(json(raised[0])["level"].toString(), QString("CLEARED"));
  EXPECT_EQ(telemetry.health(), QString("OK"));
}

TEST(Telemetry, ACycleReportsItsPeakAndRmsLoadsThenStartsAfresh) {
  TelemetryModel telemetry = model();
  telemetry.setCell(0, QStringLiteral("running"), QStringLiteral("Conveyor to fixture"), 5.0);
  // Joint 1 at 30 N*m for 1 s, then 60 N*m for 3 s: peak 60, RMS
  // sqrt((900 + 3 * 3600) / 4) = 54.1 N*m.
  for (int i = 0; i < 100; i++) {
    telemetry.sample(0, {0, 0, 0}, {30.0, 0.0, 0.0}, 2.0, true, 0.01);
  }
  for (int i = 0; i < 300; i++) {
    telemetry.sample(0, {0, 0, 0}, {60.0, 0.0, 0.0}, 2.0, true, 0.01);
  }
  const TelemetryMessage cycle = telemetry.cycleCompleted(9, 1, 4.0);
  EXPECT_EQ(cycle.topic, QString("factory/cell1/robot1/cycle"));
  EXPECT_TRUE(cycle.retain);
  const QJsonObject report = json(cycle);
  EXPECT_EQ(report["count"].toInt(), 1);
  EXPECT_TRUE(report["on_takt"].toBool());
  EXPECT_EQ(report["parts_per_hour"].toInt(), 900);
  const QJsonObject first = report["joints"].toArray()[0].toObject();
  EXPECT_DOUBLE_EQ(first["peak_nm"].toDouble(), 60.0);
  EXPECT_NEAR(first["rms_nm"].toDouble(), std::sqrt((900.0 + 3.0 * 3600.0) / 4.0), 0.05);
  EXPECT_NEAR(first["rms_pct"].toDouble(), 100.0 * 54.08 / 90.0, 0.1);

  // The next cycle's numbers are its own.
  telemetry.sample(0, {0, 0, 0}, {9.0, 0.0, 0.0}, 2.0, true, 1.0);
  const QJsonObject next = json(telemetry.cycleCompleted(10, 2, 6.0));
  EXPECT_DOUBLE_EQ(next["joints"].toArray()[0].toObject()["peak_nm"].toDouble(), 9.0);
  EXPECT_FALSE(next["on_takt"].toBool()); // 6 s against a 5 s takt
}

TEST(Telemetry, TheCellsStateIsAnnouncedOnlyWhenItChanges) {
  TelemetryModel telemetry = model();
  const QList<TelemetryMessage> started =
      telemetry.setCell(1, QStringLiteral("running"), QStringLiteral("Conveyor to fixture"), 5.0);
  ASSERT_EQ(started.size(), 1);
  EXPECT_EQ(json(started[0])["state"].toString(), QString("RUNNING"));
  EXPECT_DOUBLE_EQ(json(started[0])["takt_seconds"].toDouble(), 5.0);
  EXPECT_TRUE(telemetry.setCell(2, QStringLiteral("running"), QStringLiteral("Conveyor to fixture"), 5.0).isEmpty());
  EXPECT_EQ(json(telemetry.setCell(3, QStringLiteral("stopping"), QStringLiteral("Conveyor to fixture"), 5.0)[0])
                ["state"]
                    .toString(),
            QString("STOPPING"));
}

TEST(Telemetry, ACyclesRmsIsAgainstTheContinuousRating) {
  // Rated 90 N*m peak, 30 continuous: 24 N*m steady is 27 % of the peak
  // and 80 % of what the motor can keep up.
  TelemetryModel telemetry(QStringLiteral("factory/cell1/robot1"));
  telemetry.setArm(QStringLiteral("Warehouse arm"), {QString()}, {90.0}, {30.0});
  for (int i = 0; i < 100; i++) {
    telemetry.sample(0, {0.0}, {24.0}, 2.0, true, 0.01);
  }
  const QJsonObject joint = json(telemetry.cycleCompleted(1, 1, 1.0))["joints"].toArray()[0].toObject();
  EXPECT_DOUBLE_EQ(joint["peak_pct"].toDouble(), 26.7);
  EXPECT_DOUBLE_EQ(joint["rms_pct"].toDouble(), 80.0);
  EXPECT_DOUBLE_EQ(json(telemetry.info(1))["joints"].toArray()[0].toObject()["continuous_nm"].toDouble(), 30.0);
}
