#include "param_panel.h"

#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QLabel>
#include <QSpinBox>
#include <QPushButton>
#include <QSignalBlocker>

ParamPanel::ParamPanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  auto* mainLayout = new QVBoxLayout(this);

  auto* row = new QHBoxLayout;
  row->addWidget(new QLabel(kParamName, this));

  _valueSpin = new QSpinBox(this);
  _valueSpin->setRange(0, 100);
  row->addWidget(_valueSpin);

  _refreshButton = new QPushButton("Refresh", this);
  connect(_refreshButton, &QPushButton::clicked, this, &ParamPanel::onRefreshClicked);
  row->addWidget(_refreshButton);

  _setButton = new QPushButton("Set", this);
  connect(_setButton, &QPushButton::clicked, this, &ParamPanel::onSetClicked);
  row->addWidget(_setButton);

  mainLayout->addLayout(row);

  _statusLabel = new QLabel("Waiting for vehicle...", this);
  mainLayout->addWidget(_statusLabel);

  connect(_receiver, &MavlinkReceiver::paramValueReceived, this, &ParamPanel::onParamValueReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &ParamPanel::onRefreshClicked);
}

void ParamPanel::onRefreshClicked()
{
  _statusLabel->setText("Requesting...");
  _receiver->requestParam(kParamName);
}

void ParamPanel::onSetClicked()
{
  const quint8 paramType = _hasKnownType ? _lastParamType : MAV_PARAM_TYPE_INT32;
  _receiver->setParam(kParamName, static_cast<float>(_valueSpin->value()), paramType);
  _statusLabel->setText(QString("Sent %1 = %2, waiting for confirmation...").arg(kParamName).arg(_valueSpin->value()));
}

void ParamPanel::onParamValueReceived(const QString& paramId, float value, quint8 paramType)
{
  if (paramId != kParamName)
  {
    return;
  }

  _lastParamType = paramType;
  _hasKnownType = true;

  const QSignalBlocker blocker(_valueSpin);
  _valueSpin->setValue(static_cast<int>(value));

  _statusLabel->setText(QString("%1 = %2").arg(kParamName).arg(value));
}
