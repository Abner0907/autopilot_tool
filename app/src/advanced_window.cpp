#include "advanced_window.h"

#include "mavlink_send_panel.h"
#include "screen_scaling.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDoubleValidator>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTabWidget>
#include <QTableWidget>
#include <QVBoxLayout>

#include <cmath>

namespace
{
enum
{
  kColumnTime = 0,
  kColumnName,
  kColumnValue,
  kColumnType,
  kColumnNote,
  kColumnCount
};

// A PARAM_SET/PARAM_VALUE param_id is 16 bytes on the wire, not
// NUL-terminated when it uses all 16 - anything longer is silently
// truncated by MavlinkReceiver::setParam(), so stop it at the input instead
// of sending a name the operator didn't mean.
constexpr int kMaxParamIdLength = 16;

// The log is a debugging aid, not a record: a full parameter fetch from
// another window would otherwise grow it without bound.
constexpr int kMaxLogRows = 500;

struct TypeEntry
{
  quint8 type;
  const char* label;
};

// Every type MAV_PARAM_TYPE defines. PX4 uses INT32/REAL32 almost
// exclusively, but this window exists precisely for the cases the normal UI
// doesn't cover.
constexpr TypeEntry kTypes[] = {
  { MAV_PARAM_TYPE_UINT8, "UINT8" },   { MAV_PARAM_TYPE_INT8, "INT8" },     { MAV_PARAM_TYPE_UINT16, "UINT16" },
  { MAV_PARAM_TYPE_INT16, "INT16" },   { MAV_PARAM_TYPE_UINT32, "UINT32" }, { MAV_PARAM_TYPE_INT32, "INT32" },
  { MAV_PARAM_TYPE_UINT64, "UINT64" }, { MAV_PARAM_TYPE_INT64, "INT64" },   { MAV_PARAM_TYPE_REAL32, "REAL32" },
  { MAV_PARAM_TYPE_REAL64, "REAL64" },
};
}  // namespace

AdvancedWindow::AdvancedWindow(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  setWindowTitle("Advanced");
  setWindowFlag(Qt::Window);
  // Desktop size, clamped to the screen if it does not fit (and kept
  // as-is if the screen cannot be measured) - see screen_scaling.h.
  ScreenScaling::applyPreferredSize(this, 800, 640);

  auto* outerLayout = new QVBoxLayout(this);
  auto* tabs = new QTabWidget(this);
  outerLayout->addWidget(tabs);

  auto* paramPage = new QWidget(tabs);
  auto* layout = new QVBoxLayout(paramPage);

  auto* warning = new QLabel("Sends PARAM_SET with whatever name, type and value you enter - no metadata check, no "
                             "range check. A wrong type is not a display problem: the vehicle decodes the value "
                             "using the type you send here.",
                             this);
  warning->setWordWrap(true);
  warning->setStyleSheet("color: #e6c200;");
  layout->addWidget(warning);

  // --- Parameter entry ---
  auto* entryRow = new QHBoxLayout;

  entryRow->addWidget(new QLabel("Parameter:", this));
  _nameEdit = new QLineEdit(this);
  _nameEdit->setMaxLength(kMaxParamIdLength);
  _nameEdit->setPlaceholderText("e.g. COM_STEAL_MODE");
  connect(_nameEdit, &QLineEdit::textChanged, this, [this]() { updateEnabledState(); });
  entryRow->addWidget(_nameEdit, /*stretch=*/1);

  entryRow->addWidget(new QLabel("Type:", this));
  _typeCombo = new QComboBox(this);
  for (const auto& entry : kTypes)
  {
    _typeCombo->addItem(entry.label, entry.type);
  }
  // INT32 is what PX4 uses for every non-float parameter, so it is the
  // right default for a window that mostly exists to poke at those.
  _typeCombo->setCurrentIndex(_typeCombo->findData(MAV_PARAM_TYPE_INT32));
  entryRow->addWidget(_typeCombo);

  entryRow->addWidget(new QLabel("Value:", this));
  _valueEdit = new QLineEdit(this);
  // Accepts integers and reals alike; which of the two is actually sent is
  // decided by the type combo, not by how the number is written here.
  auto* validator = new QDoubleValidator(this);
  validator->setNotation(QDoubleValidator::StandardNotation);
  _valueEdit->setValidator(validator);
  _valueEdit->setPlaceholderText("0");
  connect(_valueEdit, &QLineEdit::textChanged, this, [this]() { updateEnabledState(); });
  connect(_valueEdit, &QLineEdit::returnPressed, this, &AdvancedWindow::onSetClicked);
  entryRow->addWidget(_valueEdit);

  layout->addLayout(entryRow);

  // --- Actions ---
  auto* buttonRow = new QHBoxLayout;

  _setButton = new QPushButton("Set (PARAM_SET)", this);
  connect(_setButton, &QPushButton::clicked, this, &AdvancedWindow::onSetClicked);
  buttonRow->addWidget(_setButton);

  _readButton = new QPushButton("Read (PARAM_REQUEST_READ)", this);
  connect(_readButton, &QPushButton::clicked, this, &AdvancedWindow::onReadClicked);
  buttonRow->addWidget(_readButton);

  _onlyThisParam = new QCheckBox("Only log the parameter above", this);
  _onlyThisParam->setChecked(true);
  buttonRow->addWidget(_onlyThisParam);

  buttonRow->addStretch();
  layout->addLayout(buttonRow);

  _statusLabel = new QLabel(this);
  _statusLabel->setWordWrap(true);
  layout->addWidget(_statusLabel);

  // --- PARAM_VALUE log ---
  _table = new QTableWidget(0, kColumnCount, this);
  _table->setHorizontalHeaderLabels({ "Time", "Parameter", "Value", "Type", "Note" });
  _table->horizontalHeader()->setSectionResizeMode(kColumnNote, QHeaderView::Stretch);
  _table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  _table->setSelectionBehavior(QAbstractItemView::SelectRows);
  _table->verticalHeader()->setVisible(false);
  layout->addWidget(_table, /*stretch=*/1);

  tabs->addTab(paramPage, "Parameter");
  tabs->addTab(new MavlinkSendPanel(_receiver, tabs), "Send message");

  connect(_receiver, &MavlinkReceiver::paramValueReceived, this, &AdvancedWindow::onParamValueReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &AdvancedWindow::onVehicleDiscovered);

  updateEnabledState();
}

QString AdvancedWindow::typeName(quint8 paramType)
{
  for (const auto& entry : kTypes)
  {
    if (entry.type == paramType)
    {
      return entry.label;
    }
  }
  return QString("type %1").arg(paramType);
}

quint8 AdvancedWindow::selectedType() const
{
  return static_cast<quint8>(_typeCombo->currentData().toUInt());
}

void AdvancedWindow::updateEnabledState()
{
  const bool hasVehicle = _receiver->hasVehicle();
  const bool hasName = !_nameEdit->text().trimmed().isEmpty();

  bool valueValid = false;
  _valueEdit->text().toDouble(&valueValid);

  _setButton->setEnabled(hasVehicle && hasName && valueValid);
  _readButton->setEnabled(hasVehicle && hasName);

  if (!hasVehicle)
  {
    setStatus("Waiting for a vehicle heartbeat - parameter traffic has nowhere to go until then.", "#e6c200");
  }
  else if (_statusLabel->text().startsWith("Waiting for a vehicle"))
  {
    setStatus(QString());
  }
}

void AdvancedWindow::setStatus(const QString& message, const QString& color)
{
  _statusLabel->setStyleSheet(color.isEmpty() ? QString() : QString("color: %1;").arg(color));
  _statusLabel->setText(message);
}

void AdvancedWindow::onVehicleDiscovered()
{
  updateEnabledState();
}

void AdvancedWindow::onSetClicked()
{
  const QString name = _nameEdit->text().trimmed();
  bool valueValid = false;
  const double value = _valueEdit->text().toDouble(&valueValid);
  if (name.isEmpty() || !valueValid || !_receiver->hasVehicle())
  {
    return;
  }

  _pendingName = name;
  _pendingValue = value;
  _receiver->setParam(name, value, selectedType());

  appendRow(name, value, selectedType(), "PARAM_SET sent");
  setStatus(QString("PARAM_SET sent for %1. Waiting for the vehicle's PARAM_VALUE...").arg(name));
}

void AdvancedWindow::onReadClicked()
{
  const QString name = _nameEdit->text().trimmed();
  if (name.isEmpty() || !_receiver->hasVehicle())
  {
    return;
  }

  // A read is not a confirmation of anything we sent, so it must not arm
  // the "matches/differs" check below.
  _pendingName.clear();
  _receiver->requestParam(name);
  setStatus(QString("PARAM_REQUEST_READ sent for %1.").arg(name));
}

void AdvancedWindow::onParamValueReceived(const QString& paramId, double value, quint8 paramType)
{
  const bool isPending = !_pendingName.isEmpty() && paramId == _pendingName;

  if (_onlyThisParam->isChecked() && paramId != _nameEdit->text().trimmed() && !isPending)
  {
    return;
  }

  QString note;
  if (isPending)
  {
    // The vehicle echoes the value it actually stored, which is not always
    // the value that was sent: it clamps, rounds to the parameter's real
    // type, or refuses outright. Comparing the two is the only way to tell
    // "accepted" from "acknowledged".
    const bool matches = std::fabs(value - _pendingValue) <= 1e-6 * qMax(1.0, std::fabs(_pendingValue));
    note = matches ? "Confirmed - vehicle stored this value"
                   : QString("Vehicle stored %1, not the %2 that was sent").arg(value).arg(_pendingValue);
    setStatus(note, matches ? "#2eb82e" : "#e6c200");
    _pendingName.clear();
  }

  appendRow(paramId, value, paramType, note.isEmpty() ? QString("PARAM_VALUE") : note);
}

void AdvancedWindow::appendRow(const QString& paramId, double value, quint8 paramType, const QString& note)
{
  _table->insertRow(0);
  _table->setItem(0, kColumnTime, new QTableWidgetItem(QDateTime::currentDateTime().toString("HH:mm:ss.zzz")));
  _table->setItem(0, kColumnName, new QTableWidgetItem(paramId));
  // 'g' with 10 significant digits: enough to show a REAL32 exactly without
  // turning every integer parameter into 3.0000000000.
  _table->setItem(0, kColumnValue, new QTableWidgetItem(QString::number(value, 'g', 10)));
  _table->setItem(0, kColumnType, new QTableWidgetItem(typeName(paramType)));
  _table->setItem(0, kColumnNote, new QTableWidgetItem(note));

  while (_table->rowCount() > kMaxLogRows)
  {
    _table->removeRow(_table->rowCount() - 1);
  }

  _table->resizeColumnsToContents();
  _table->horizontalHeader()->setSectionResizeMode(kColumnNote, QHeaderView::Stretch);
}
