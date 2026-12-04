#pragma once

#include <QByteArray>
#include <QList>
#include <QString>
#include <QStringList>

namespace robotarm {

// What the robot reports about itself, the way connected factory equipment
// does: as MQTT messages under one topic root in a Unified Namespace
// (enterprise/site/area/cell/machine - "factory/cell1/robot1" by default),
// each a small JSON object with a millisecond timestamp "ts":
//
//   <root>/info    retained, on connecting - what this machine is: the arm,
//                  its joints and their peak and continuous torque ratings
//                  (the "birth" message late subscribers get straight away)
//   <root>/state   retained - "state" (RUNNING / STOPPING / IDLE, or
//                  OFFLINE: the broker publishes that one itself, as the
//                  connection's last will, if the app vanishes) and
//                  "health" (OK / WARNING / FAULT: the worst joint's load
//                  level), the work cell and its takt
//   <root>/joints  10 times a second - every joint's angle, torque, rating
//                  and load (% of rating) with its level, and the payload
//   <root>/cycle   retained, after each work cell cycle - its count and
//                  time against the takt, parts per hour, and every joint's
//                  peak load (% of its peak rating) and RMS load (% of its
//                  continuous rating: the heat it builds up) over that cycle
//   <root>/alarm   on every change of a joint's level - raised to WARNING
//                  (60 % of its rating, the gauges' amber) or FAULT (90 %,
//                  their red), or CLEARED back to normal, with 2 points of
//                  hysteresis so a load hovering at a threshold doesn't
//                  chatter
//
// This class only makes the messages (no network - see TelemetryPublisher
// for that), so what goes on the wire is testable on its own.
struct TelemetryMessage {
  QString topic;
  QByteArray payload; // compact JSON
  bool retain = false;
  quint8 qos = 0;
};

class TelemetryModel {
public:
  explicit TelemetryModel(QString root);

  const QString &root() const { return _root; }

  // The machine's description: its name, and each joint's (empty = "Joint
  // N") with its peak torque rating (what loads and alarms are against)
  // and its continuous rating (what a cycle's RMS is against; empty = the
  // peaks). Resets the joints' levels and the cycle's statistics if the
  // joint count changes.
  void setArm(const QString &name, const QStringList &joint_names, const QList<double> &rated_torques,
              const QList<double> &continuous_torques = {});

  // One reading of the arm, `dt` seconds after the previous one: angles
  // (deg), torques (N*m), the payload (kg) and whether the torques count
  // the loads of moving (Dynamic mode). Returns what it raises at once:
  // alarms for joints whose level changed, and a new state message if the
  // health did.
  QList<TelemetryMessage> sample(qint64 ts, const QList<double> &angles, const QList<double> &torques,
                                 double payload_kg, bool dynamic, double dt);

  // The work cell's state ("idle", "running", "stopping"), name and takt.
  // Returns a state message if anything changed.
  QList<TelemetryMessage> setCell(qint64 ts, const QString &state, const QString &cell, double takt_seconds);

  // A work cell cycle finished: the cycle message - with every joint's
  // peak and RMS load since the previous one - and a fresh start for the
  // next cycle's statistics.
  TelemetryMessage cycleCompleted(qint64 ts, int count, double seconds);

  TelemetryMessage info(qint64 ts) const;
  TelemetryMessage state(qint64 ts) const;
  TelemetryMessage joints(qint64 ts) const; // the latest reading
  // The last will: what the broker announces if the connection drops.
  TelemetryMessage offline() const;

  // "OK", "WARNING" or "FAULT" - the worst joint's level now.
  QString health() const;

private:
  enum class Level { Normal, Warning, Fault };
  static QString levelName(Level level);
  Level levelFor(size_t joint, double ratio) const;
  QString jointName(int joint) const;
  TelemetryMessage message(const QString &leaf, const QByteArray &payload, bool retain, quint8 qos) const;

  QString _root;
  QString _arm;
  QStringList _names;
  QList<double> _rated;
  QList<double> _continuous;
  QList<double> _angles;
  QList<double> _torques;
  QList<Level> _levels;
  double _payload = 0.0;
  bool _dynamic = false;
  QString _cellState = QStringLiteral("idle");
  QString _cell;
  double _takt = 0.0;
  // Since the last cycle ended: each joint's peak |torque|, the integral
  // of torque^2, and how long that covers.
  QList<double> _cyclePeak;
  QList<double> _cycleSquares;
  double _cycleSeconds = 0.0;
};

} // namespace robotarm
