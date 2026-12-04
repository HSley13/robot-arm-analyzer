#include "telemetry_model.hpp"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>
#include <cmath>

namespace robotarm {

namespace {

// The gauges' amber and red, as fractions of a joint's rating; a level is
// left only once the load is kHysteresis below its threshold.
constexpr double kWarning = 0.60;
constexpr double kFault = 0.90;
constexpr double kHysteresis = 0.02;

// Readable numbers on the wire: to 1 decimal (N*m, deg, %) or 2 (kg, s) -
// plenty for a dashboard. Dividing by a power of ten, not multiplying by
// 0.1, so 32.3 goes out as 32.3 and not 32.300000000000004.
double round_to(double value, int decimals) {
  const double scale = std::pow(10.0, decimals);
  return std::round(value * scale) / scale;
}

QByteArray compact(const QJsonObject &object) { return QJsonDocument(object).toJson(QJsonDocument::Compact); }

} // namespace

TelemetryModel::TelemetryModel(QString root) : _root(std::move(root)) {}

void TelemetryModel::setArm(const QString &name, const QStringList &joint_names, const QList<double> &rated_torques,
                            const QList<double> &continuous_torques) {
  _arm = name;
  _names = joint_names;
  _rated = rated_torques;
  _continuous = continuous_torques.size() == rated_torques.size() ? continuous_torques : rated_torques;
  const qsizetype n = rated_torques.size();
  if (_levels.size() != n) {
    _levels = QList<Level>(n, Level::Normal);
    _angles = QList<double>(n, 0.0);
    _torques = QList<double>(n, 0.0);
    _cyclePeak = QList<double>(n, 0.0);
    _cycleSquares = QList<double>(n, 0.0);
    _cycleSeconds = 0.0;
  }
}

QString TelemetryModel::levelName(Level level) {
  switch (level) {
  case Level::Fault:
    return QStringLiteral("FAULT");
  case Level::Warning:
    return QStringLiteral("WARNING");
  default:
    return QStringLiteral("OK");
  }
}

TelemetryModel::Level TelemetryModel::levelFor(size_t joint, double ratio) const {
  const Level current = _levels[static_cast<qsizetype>(joint)];
  const Level rising = ratio >= kFault ? Level::Fault : ratio >= kWarning ? Level::Warning : Level::Normal;
  if (rising > current) {
    return rising;
  }
  const Level falling = ratio >= kFault - kHysteresis     ? Level::Fault
                        : ratio >= kWarning - kHysteresis ? Level::Warning
                                                          : Level::Normal;
  return std::min(current, falling);
}

QString TelemetryModel::jointName(int joint) const {
  const QString name = joint < _names.size() ? _names[joint] : QString();
  return name.isEmpty() ? QStringLiteral("Joint %1").arg(joint + 1) : name;
}

TelemetryMessage TelemetryModel::message(const QString &leaf, const QByteArray &payload, bool retain,
                                         quint8 qos) const {
  return {_root + QLatin1Char('/') + leaf, payload, retain, qos};
}

QString TelemetryModel::health() const {
  Level worst = Level::Normal;
  for (const Level level : _levels) {
    worst = std::max(worst, level);
  }
  return levelName(worst);
}

QList<TelemetryMessage> TelemetryModel::sample(qint64 ts, const QList<double> &angles, const QList<double> &torques,
                                               double payload_kg, bool dynamic, double dt) {
  QList<TelemetryMessage> raised;
  const qsizetype n = std::min(torques.size(), _rated.size());
  const QString health_before = health();
  _payload = payload_kg;
  _dynamic = dynamic;
  for (qsizetype i = 0; i < n; i++) {
    const double torque = torques[i];
    _torques[i] = torque;
    _angles[i] = i < angles.size() ? angles[i] : 0.0;
    _cyclePeak[i] = std::max(_cyclePeak[i], std::abs(torque));
    _cycleSquares[i] += torque * torque * std::max(0.0, dt);

    const double rated = _rated[i];
    const double ratio = rated > 0.0 ? std::abs(torque) / rated : 0.0;
    const Level level = levelFor(static_cast<size_t>(i), ratio);
    if (level == _levels[i]) {
      continue;
    }
    const bool cleared = level == Level::Normal;
    QJsonObject alarm{{"ts", ts},
                      {"joint", jointName(static_cast<int>(i))},
                      {"level", cleared ? QStringLiteral("CLEARED") : levelName(level)},
                      {"from", levelName(_levels[i])},
                      {"load_pct", round_to(100.0 * ratio, 1)},
                      {"torque_nm", round_to(torque, 1)},
                      {"rated_nm", rated}};
    alarm["message"] = cleared ? QStringLiteral("%1 back under %2 % of its rated torque")
                                     .arg(jointName(static_cast<int>(i)))
                                     .arg(qRound(100.0 * kWarning))
                               : QStringLiteral("%1 at %2 % of its rated torque")
                                     .arg(jointName(static_cast<int>(i)))
                                     .arg(qRound(100.0 * ratio));
    _levels[i] = level;
    raised.append(message(QStringLiteral("alarm"), compact(alarm), false, 1));
  }
  _cycleSeconds += std::max(0.0, dt);
  if (health() != health_before) {
    raised.append(state(ts));
  }
  return raised;
}

QList<TelemetryMessage> TelemetryModel::setCell(qint64 ts, const QString &state_name, const QString &cell,
                                                double takt_seconds) {
  if (state_name == _cellState && cell == _cell && takt_seconds == _takt) {
    return {};
  }
  _cellState = state_name;
  _cell = cell;
  _takt = takt_seconds;
  return {state(ts)};
}

TelemetryMessage TelemetryModel::cycleCompleted(qint64 ts, int count, double seconds) {
  QJsonArray joints;
  for (qsizetype i = 0; i < _rated.size(); i++) {
    const double rated = _rated[i];
    const double continuous = _continuous[i];
    const double rms = _cycleSeconds > 0.0 ? std::sqrt(_cycleSquares[i] / _cycleSeconds) : 0.0;
    joints.append(QJsonObject{{"joint", jointName(static_cast<int>(i))},
                              {"peak_nm", round_to(_cyclePeak[i], 1)},
                              {"peak_pct", rated > 0.0 ? round_to(100.0 * _cyclePeak[i] / rated, 1) : 0.0},
                              {"rms_nm", round_to(rms, 1)},
                              {"rms_pct", continuous > 0.0 ? round_to(100.0 * rms / continuous, 1) : 0.0}});
    _cyclePeak[i] = 0.0;
    _cycleSquares[i] = 0.0;
  }
  _cycleSeconds = 0.0;
  const QJsonObject cycle{{"ts", ts},
                          {"cell", _cell},
                          {"count", count},
                          {"seconds", round_to(seconds, 2)},
                          {"takt_seconds", _takt},
                          {"on_takt", _takt <= 0.0 || seconds <= _takt + 0.05},
                          {"parts_per_hour", seconds > 0.0 ? qRound(3600.0 / seconds) : 0},
                          {"joints", joints}};
  return message(QStringLiteral("cycle"), compact(cycle), true, 1);
}

TelemetryMessage TelemetryModel::info(qint64 ts) const {
  QJsonArray joints;
  for (qsizetype i = 0; i < _rated.size(); i++) {
    joints.append(QJsonObject{
        {"joint", jointName(static_cast<int>(i))}, {"rated_nm", _rated[i]}, {"continuous_nm", _continuous[i]}});
  }
  const QJsonObject info{{"ts", ts}, {"arm", _arm}, {"joints", joints},
                         {"thresholds_pct", QJsonObject{{"warning", 100.0 * kWarning}, {"fault", 100.0 * kFault}}}};
  return message(QStringLiteral("info"), compact(info), true, 1);
}

TelemetryMessage TelemetryModel::state(qint64 ts) const {
  const QJsonObject state{{"ts", ts},
                          {"state", _cellState.toUpper()},
                          {"health", health()},
                          {"cell", _cell},
                          {"takt_seconds", _takt}};
  return message(QStringLiteral("state"), compact(state), true, 1);
}

TelemetryMessage TelemetryModel::joints(qint64 ts) const {
  QJsonArray joints;
  for (qsizetype i = 0; i < _rated.size(); i++) {
    const double rated = _rated[i];
    joints.append(QJsonObject{{"joint", jointName(static_cast<int>(i))},
                              {"angle_deg", round_to(_angles[i], 1)},
                              {"torque_nm", round_to(_torques[i], 1)},
                              {"rated_nm", rated},
                              {"load_pct", rated > 0.0 ? round_to(100.0 * std::abs(_torques[i]) / rated, 1) : 0.0},
                              {"level", levelName(_levels[i])}});
  }
  const QJsonObject reading{{"ts", ts},
                            {"payload_kg", round_to(_payload, 2)},
                            {"mode", _dynamic ? QStringLiteral("dynamic") : QStringLiteral("static")},
                            {"joints", joints}};
  return message(QStringLiteral("joints"), compact(reading), false, 0);
}

TelemetryMessage TelemetryModel::offline() const {
  const QJsonObject state{{"state", QStringLiteral("OFFLINE")}, {"health", QStringLiteral("UNKNOWN")}};
  return message(QStringLiteral("state"), compact(state), true, 1);
}

} // namespace robotarm
