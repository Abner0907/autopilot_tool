#include "param_panel.h"

#include "param_metadata.h"
#include "vehicle_param_metadata.h"

#include <QFont>
#include <QFrame>
#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QLabel>
#include <QComboBox>
#include <QPushButton>
#include <QSignalBlocker>

ParamPanel::ParamPanel(MavlinkReceiver* receiver, VehicleParamMetadata* metadata, QWidget* parent)
  : QWidget(parent), _receiver(receiver), _metadata(metadata), _mainLayout(new QVBoxLayout(this))
{
  _mainLayout->setContentsMargins(0, 0, 0, 0);
  _mainLayout->setSpacing(8);
  // COM_STEAL_MODE, PX4 enum:
  //  @value 0 Disabled
  //  @value 1 Turnoff Led
  //  @value 2 Turnoff Led and Sounds
  //  @value 3 Led Flash Fast
  //  @value 5 Cycle Led Color
  addParamRow("COM_STEAL_MODE", MAV_PARAM_TYPE_INT32,
              { { 0, "Disabled" }, { 1, "Turnoff Led" }, { 2, "Turnoff Led and Sounds" }, { 3, "Led Flash Fast" }, { 5, "Cycle Led Color" } });

  // LED_STROB_EN, PX4 enum:
  //  @value 0 Strobe light disabled
  //  @value 1 Strobe light from boot
  //  @value 2 Strobe light while armed
  addParamRow(
      "LED_STROB_EN", MAV_PARAM_TYPE_INT32,
      { { 0, "Strobe light disabled" }, { 1, "Strobe light from boot" }, { 2, "Strobe light while armed" } });

  // The vehicle's own metadata names these values better than the lists
  // above can: they are vendor parameters, and the firmware is the only
  // thing that knows what its own codes mean.
  if (_metadata)
  {
    connect(_metadata, &VehicleParamMetadata::metadataChanged, this, &ParamPanel::applyMetadata);
    applyMetadata();
  }

  connect(_receiver, &MavlinkReceiver::paramValueReceived, this, &ParamPanel::onParamValueReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, [this]() {
    for (const auto& row : _params)
    {
      requestParam(row.name);
    }
  });
}

void ParamPanel::addParamRow(const QString& name, quint8 defaultType, const QVector<EnumEntry>& enumValues)
{
  ParamRow row;
  row.name = name;
  row.defaultType = defaultType;
  row.lastType = defaultType;

  auto* rowWidget = new QFrame(this);
  rowWidget->setObjectName("subCard");
  auto* rowLayout = new QHBoxLayout(rowWidget);
  rowLayout->setContentsMargins(12, 7, 12, 7);
  rowLayout->setSpacing(8);

  QFont mono("monospace");
  mono.setStyleHint(QFont::TypeWriter);
  mono.setPixelSize(11);

  auto* nameLabel = new QLabel(name, rowWidget);
  nameLabel->setFont(mono);
  nameLabel->setStyleSheet("font-size: 11px; font-weight: 700;");
  nameLabel->setMinimumWidth(115);
  rowLayout->addWidget(nameLabel);
  row.nameLabel = nameLabel;

  auto* combo = new QComboBox(rowWidget);
  combo->setEditable(true);
  combo->setInsertPolicy(QComboBox::NoInsert);
  combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  combo->setMinimumContentsLength(14);
  for (const auto& entry : enumValues)
  {
    combo->addItem(QString("%1: %2").arg(entry.value).arg(entry.label), entry.value);
  }
  rowLayout->addWidget(combo, /*stretch=*/1);
  row.combo = combo;
  row.builtInValues = enumValues;

  auto* refreshButton = new QPushButton("Refresh", rowWidget);
  refreshButton->setCursor(Qt::PointingHandCursor);
  connect(refreshButton, &QPushButton::clicked, this, [this, name]() { requestParam(name); });
  rowLayout->addWidget(refreshButton);

  auto* setButton = new QPushButton("Set", rowWidget);
  setButton->setObjectName("softPrimary");
  setButton->setCursor(Qt::PointingHandCursor);
  connect(setButton, &QPushButton::clicked, this, [this, name]() { setParamFromUi(name); });
  rowLayout->addWidget(setButton);

  auto* statusLabel = new QLabel("Waiting...", rowWidget);
  statusLabel->setObjectName("paramPill");
  statusLabel->setFont(mono);
  statusLabel->setMaximumWidth(160);
  rowLayout->addWidget(statusLabel);
  row.statusLabel = statusLabel;

  _mainLayout->addWidget(rowWidget);
  applyMetadataToRow(row);
  _params.insert(name, row);
}

void ParamPanel::applyMetadata()
{
  for (auto it = _params.begin(); it != _params.end(); ++it)
  {
    applyMetadataToRow(*it);
  }
}

void ParamPanel::applyMetadataToRow(ParamRow& row)
{
  const ParamMetadata::Info* meta = ParamMetadata::info(row.name);

  if (row.nameLabel)
  {
    // The description belongs on the name, where the eye already is; the
    // row itself has no room for a sentence.
    QString tooltip = meta ? meta->shortDesc : QString();
    if (meta && !meta->longDesc.isEmpty() && meta->longDesc != meta->shortDesc)
    {
      tooltip += tooltip.isEmpty() ? meta->longDesc : "\n\n" + meta->longDesc;
    }
    row.nameLabel->setToolTip(tooltip);
  }

  if (!row.combo)
  {
    return;
  }

  // Only the vehicle's own metadata replaces the list this row was built
  // with. The bundled parameters.xml must not: these are vendor
  // parameters, and the lists above are newer than the vendored copy - it
  // is missing values that exist on the aircraft.
  const ParamMetadata::Info* fromVehicle = ParamMetadata::vehicleInfo(row.name);
  QVector<EnumEntry> values = row.builtInValues;
  if (fromVehicle && !fromVehicle->enumValues.isEmpty())
  {
    values.clear();
    for (const ParamMetadata::EnumValue& entry : fromVehicle->enumValues)
    {
      values.append({ static_cast<int>(entry.code), entry.label });
    }
  }

  // The text on screen is the value the vehicle last reported (or what the
  // user has typed); rebuilding the list must not silently change it.
  const QString currentText = row.combo->currentText();
  const QVariant currentData = row.combo->currentIndex() >= 0 ? row.combo->currentData() : QVariant();

  const QSignalBlocker blocker(row.combo);
  row.combo->clear();
  for (const auto& entry : values)
  {
    row.combo->addItem(QString("%1: %2").arg(entry.value).arg(entry.label), entry.value);
  }

  const int index = currentData.isValid() ? row.combo->findData(currentData) : -1;
  if (index >= 0)
  {
    row.combo->setCurrentIndex(index);
  }
  else
  {
    row.combo->setCurrentText(currentText);
  }
}

void ParamPanel::requestParam(const QString& name)
{
  auto it = _params.find(name);
  if (it == _params.end())
  {
    return;
  }
  it->statusLabel->setText("Requesting...");
  _receiver->requestParam(name);
}

void ParamPanel::setParamFromUi(const QString& name)
{
  auto it = _params.find(name);
  if (it == _params.end())
  {
    return;
  }
  ParamRow& row = *it;

  const QString text = row.combo->currentText().trimmed();

  // An exact match against a known enum entry's label uses that entry's
  // value; otherwise treat the text as a custom, directly-typed integer
  // (allowing values outside the known enum).
  int value = 0;
  bool ok = false;
  const int matchedIndex = row.combo->findText(text);
  if (matchedIndex >= 0)
  {
    value = row.combo->itemData(matchedIndex).toInt();
    ok = true;
  }
  else
  {
    value = text.toInt(&ok);
  }

  if (!ok)
  {
    row.statusLabel->setText(QString("Invalid value: %1").arg(text));
    return;
  }

  const quint8 paramType = row.hasKnownType ? row.lastType : row.defaultType;
  _receiver->setParam(name, static_cast<double>(value), paramType);
  row.statusLabel->setText(QString("Sent %1 = %2, waiting for confirmation...").arg(name).arg(value));
}

void ParamPanel::onParamValueReceived(const QString& paramId, double value, quint8 paramType)
{
  auto it = _params.find(paramId);
  if (it == _params.end())
  {
    return;
  }
  ParamRow& row = *it;

  row.lastType = paramType;
  row.hasKnownType = true;

  const int intValue = static_cast<int>(value);
  const int index = row.combo->findData(intValue);

  const QSignalBlocker blocker(row.combo);
  if (index >= 0)
  {
    row.combo->setCurrentIndex(index);
    row.statusLabel->setText(QString("%1 = %2").arg(paramId, row.combo->currentText()));
  }
  else
  {
    // Value outside the known enum: show it as a plain number in the
    // editable field rather than silently snapping to some other entry.
    row.combo->setCurrentText(QString::number(intValue));
    row.statusLabel->setText(QString("%1 = %2 (custom value)").arg(paramId).arg(value));
  }
}
