#include "telemetry_publisher.hpp"

#include <QDateTime>
#include <QVariant>
#include <QtMqtt/QMqttTopicName>

#include "arm_controller.hpp"
#include "task_controller.hpp"

namespace robotarm {

namespace {

QList<double> numbers(const QVariantList &values) {
  QList<double> result;
  result.reserve(values.size());
  for (const QVariant &value : values) {
    result.append(value.toDouble());
  }
  return result;
}

} // namespace

TelemetryPublisher::TelemetryPublisher(ArmController *arm, TaskController *task, Options options, QObject *parent)
    : QObject(parent), _arm(arm), _task(task), _options(std::move(options)), _model(_options.root) {
  _client.setHostname(_options.host);
  _client.setPort(_options.port);
  _client.setClientId(QStringLiteral("robotarm-%1").arg(QDateTime::currentMSecsSinceEpoch()));
  _client.setKeepAlive(10);
  const TelemetryMessage will = _model.offline();
  _client.setWillTopic(will.topic);
  _client.setWillMessage(will.payload);
  _client.setWillQoS(will.qos);
  _client.setWillRetain(will.retain);

  connect(&_client, &QMqttClient::connected, this, &TelemetryPublisher::onConnected);
  connect(&_client, &QMqttClient::disconnected, this, [this]() {
    qInfo("Telemetry: not connected to the MQTT broker at %s:%u - retrying every 2 s",
          qPrintable(_options.host), _options.port);
    _retryTimer.start();
  });
  _retryTimer.setInterval(2000);
  _retryTimer.setSingleShot(true);
  connect(&_retryTimer, &QTimer::timeout, this, [this]() {
    if (_client.state() == QMqttClient::Disconnected) {
      _client.connectToHost();
    }
  });
  _streamTimer.setInterval(_options.period_ms);
  connect(&_streamTimer, &QTimer::timeout, this, [this]() { publish(_model.joints(now())); });

  connect(_arm, &ArmController::resultsChanged, this, &TelemetryPublisher::onReading);
  connect(_task, &TaskController::cellChanged, this, &TelemetryPublisher::onCellChanged);
  connect(_task, &TaskController::cycleCompleted, this,
          [this](int count, double seconds) { publish(_model.cycleCompleted(now(), count, seconds)); });
  describeArm();
  onCellChanged();
  _clock.start();
}

TelemetryPublisher::~TelemetryPublisher() {
  // Leaving on purpose: say so (the will is only for vanishing).
  if (connected()) {
    publish(_model.offline());
    _client.disconnectFromHost();
  }
}

void TelemetryPublisher::start() {
  qInfo("Telemetry: publishing to mqtt://%s:%u under %s", qPrintable(_options.host), _options.port,
        qPrintable(_options.root));
  _client.connectToHost();
}

qint64 TelemetryPublisher::now() { return QDateTime::currentMSecsSinceEpoch(); }

void TelemetryPublisher::describeArm() {
  _rated = numbers(_arm->jointTorqueLimits());
  _armName = _arm->armName();
  QList<double> continuous;
  for (const JointConfig &joint : _arm->config().joints) {
    continuous.append(joint.continuous_rating());
  }
  _model.setArm(_armName, _arm->jointNames(), _rated, continuous);
}

void TelemetryPublisher::onReading() {
  // The arm changed (the warehouse arm swapped in, a joint added, a
  // rating edited): describe it again.
  if (numbers(_arm->jointTorqueLimits()) != _rated || _arm->armName() != _armName) {
    describeArm();
    publish(_model.info(now()));
  }
  const qint64 ms = _clock.elapsed();
  const double dt = _lastSampleMs < 0 ? 0.0 : (ms - _lastSampleMs) / 1000.0;
  _lastSampleMs = ms;
  publishAll(_model.sample(now(), numbers(_arm->jointAnglesDegrees()), numbers(_arm->jointTorques()),
                           _arm->payloadKg(), _arm->dynamicMode(), dt));
}

void TelemetryPublisher::onCellChanged() {
  publishAll(_model.setCell(now(), _task->cellState(), _task->cellName(), _task->taktSeconds()));
}

void TelemetryPublisher::onConnected() {
  qInfo("Telemetry: connected to the MQTT broker");
  describeArm();
  publish(_model.info(now()));
  publish(_model.state(now()));
  _streamTimer.start();
}

void TelemetryPublisher::publish(const TelemetryMessage &message) {
  if (connected()) {
    _client.publish(QMqttTopicName(message.topic), message.payload, message.qos, message.retain);
  }
}

void TelemetryPublisher::publishAll(const QList<TelemetryMessage> &messages) {
  for (const TelemetryMessage &message : messages) {
    publish(message);
  }
}

} // namespace robotarm
