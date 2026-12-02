#pragma once

#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QTimer>
#include <QtMqtt/QMqttClient>

#include "telemetry_model.hpp"

namespace robotarm {

class ArmController;
class TaskController;

// Publishes the robot's telemetry (TelemetryModel's messages) to an MQTT
// broker, as connected factory equipment reports to the plant's
// monitoring: the joints' loads 10 times a second, alarms and state
// changes as they happen, a report after each work cell cycle.
//
// Built on Qt's own MQTT client. The connection's last will makes the
// broker announce the robot OFFLINE if the app dies; a broker that isn't
// there, or goes away, is retried every 2 s - telemetry is never a reason
// for the robot to stop or the app to fail.
class TelemetryPublisher : public QObject {
  Q_OBJECT

public:
  struct Options {
    QString host = QStringLiteral("localhost");
    quint16 port = 1883;
    QString root = QStringLiteral("factory/cell1/robot1");
    int period_ms = 100; // how often <root>/joints goes out
  };

  TelemetryPublisher(ArmController *arm, TaskController *task, Options options, QObject *parent = nullptr);
  ~TelemetryPublisher() override;

  // Connects (and keeps reconnecting).
  void start();
  bool connected() const { return _client.state() == QMqttClient::Connected; }

private:
  void describeArm();
  void onReading();
  void onCellChanged();
  void onConnected();
  void publish(const TelemetryMessage &message);
  void publishAll(const QList<TelemetryMessage> &messages);
  static qint64 now();

  ArmController *_arm;
  TaskController *_task;
  Options _options;
  TelemetryModel _model;
  QMqttClient _client;
  QTimer _streamTimer;
  QTimer _retryTimer;
  QElapsedTimer _clock;
  qint64 _lastSampleMs = -1;
  QList<double> _rated;
  QString _armName;
};

} // namespace robotarm
