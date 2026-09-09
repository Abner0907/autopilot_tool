#include "parameter_viewer_window.h"

#include "screen_scaling.h"
#include "param_metadata.h"
#include "parameter_edit_dialog.h"
#include "vehicle_param_metadata.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QEvent>
#include <QInputDialog>
#include <QMessageBox>
#include <QMouseEvent>
#include <QTableWidget>
#include <QHeaderView>
#include <QLineEdit>
#include <QLabel>
#include <QPushButton>
#include <QProgressBar>

namespace
{
enum
{
  kColumnName = 0,
  kColumnValue,
  kColumnType,
  kColumnDescription,
  kColumnCount
};

// Second gate on parameter writing, after the click sequence. This only
// keeps the feature away from ordinary users - it is compiled into the
// binary in plain text and is not a security measure.
constexpr const char* kEditPassword = "codev";

// Per-cell data carried on the Value item: the wire type the value was
// received with, and the undecorated numeric value (its text is
// enum/bitmask-decorated for display).
enum
{
  kRoleParamType = Qt::UserRole,
  kRoleRawValue,
};
}  // namespace

ParameterViewerWindow::ParameterViewerWindow(MavlinkReceiver* receiver, VehicleParamMetadata* metadata,
                                              QWidget* parent)
  : QWidget(parent), _receiver(receiver), _metadata(metadata)
{
  ParamMetadata::ensureLoaded();

  setWindowTitle("Parameter Viewer");
  setWindowFlag(Qt::Window);
  // Desktop size, clamped to the screen if it does not fit (and kept
  // as-is if the screen cannot be measured) - see screen_scaling.h.
  ScreenScaling::applyPreferredSize(this, 900, 600);

  auto* layout = new QVBoxLayout(this);

  auto* topRow = new QHBoxLayout;
  topRow->addWidget(new QLabel("Search:", this));
  _filterEdit = new QLineEdit(this);
  _filterEdit->setPlaceholderText("Filter by name or description...");
  connect(_filterEdit, &QLineEdit::textChanged, this, &ParameterViewerWindow::onFilterTextChanged);
  topRow->addWidget(_filterEdit, /*stretch=*/1);

  _refreshButton = new QPushButton("Refresh All", this);
  _refreshButton->setEnabled(_receiver->hasVehicle());
  connect(_refreshButton, &QPushButton::clicked, this, &ParameterViewerWindow::onRefreshClicked);
  topRow->addWidget(_refreshButton);

  _metadataButton = new QPushButton("Get Descriptions", this);
  _metadataButton->setEnabled(_receiver->hasVehicle());
  _metadataButton->setToolTip(QString("Download %1 from the vehicle over MAVLink FTP.\n\n"
                                      "That file is the parameter metadata for the firmware actually\n"
                                      "running, so the descriptions, units, defaults and value names\n"
                                      "shown here come from it rather than from the copy bundled with\n"
                                      "this application.\n\n"
                                      "It is fetched automatically when a vehicle connects; this asks\n"
                                      "for it again.")
                                  .arg(VehicleParamMetadata::metadataPath()));
  connect(_metadataButton, &QPushButton::clicked, this, &ParameterViewerWindow::onMetadataClicked);
  topRow->addWidget(_metadataButton);

  _countLabel = new QLabel("Parameters: 0", this);
  _countLabel->installEventFilter(this);  // hidden edit unlock - eventFilter()
  topRow->addWidget(_countLabel);
  layout->addLayout(topRow);

  auto* metadataRow = new QHBoxLayout;
  _metadataLabel = new QLabel(this);
  _metadataLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
  metadataRow->addWidget(_metadataLabel, /*stretch=*/1);
  layout->addLayout(metadataRow);

  if (_metadata)
  {
    showMetadataStatus(_metadata->statusText(), _metadata->statusDetail(), _metadata->statusIsWarning());
    connect(_metadata, &VehicleParamMetadata::statusChanged, this,
            &ParameterViewerWindow::showMetadataStatus);
    // The rows are filled in as PARAM_VALUEs arrive, which is usually
    // before the download has finished - so they are described again once
    // it has.
    connect(_metadata, &VehicleParamMetadata::metadataChanged, this,
            &ParameterViewerWindow::applyMetadataToRows);
  }
  else
  {
    showMetadataStatus("Descriptions: bundled PX4 metadata", QString(), /*warning=*/false);
    _metadataButton->setEnabled(false);
  }

  _progressBar = new QProgressBar(this);
  _progressBar->setRange(0, 1);
  _progressBar->setValue(0);
  layout->addWidget(_progressBar);

  _table = new QTableWidget(0, kColumnCount, this);
  _table->setHorizontalHeaderLabels({ "Name", "Value", "Type", "Description" });
  _table->horizontalHeader()->setSectionResizeMode(kColumnName, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(kColumnValue, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(kColumnType, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(kColumnDescription, QHeaderView::Stretch);
  _table->verticalHeader()->setVisible(false);
  _table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  _table->setSortingEnabled(true);
  layout->addWidget(_table);

  connect(_table, &QTableWidget::cellDoubleClicked, this, &ParameterViewerWindow::onCellActivated);

  connect(_receiver, &MavlinkReceiver::paramListEntryReceived, this,
          &ParameterViewerWindow::onParamListEntryReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, [this]() {
    _refreshButton->setEnabled(true);
    _metadataButton->setEnabled(_metadata != nullptr);
  });
}

void ParameterViewerWindow::onRefreshClicked()
{
  _table->setSortingEnabled(false);
  _table->setRowCount(0);
  _rowForName.clear();
  _hasExpectedCount = false;
  _expectedCount = 0;
  _progressBar->setRange(0, 1);
  _progressBar->setValue(0);
  _countLabel->setText("Parameters: 0");
  _table->setSortingEnabled(true);

  // The descriptions come from the vehicle too, not just the values - so a
  // refresh that has never managed to fetch them tries again here rather
  // than leaving the Description column filled in from the bundled copy.
  if (_metadata)
  {
    _metadata->fetch(/*force=*/false);
  }

  _receiver->requestAllParams();
}

void ParameterViewerWindow::onMetadataClicked()
{
  if (!_metadata)
  {
    return;
  }
  // Pressed deliberately: fetch it again even if it is already loaded, so
  // a vehicle reflashed while the window was open is picked up.
  _metadata->fetch(/*force=*/true);
}

void ParameterViewerWindow::applyMetadataToRows()
{
  const bool sortingWasEnabled = _table->isSortingEnabled();
  _table->setSortingEnabled(false);

  for (int row = 0; row < _table->rowCount(); ++row)
  {
    const QTableWidgetItem* nameItem = _table->item(row, kColumnName);
    QTableWidgetItem* valueItem = _table->item(row, kColumnValue);
    QTableWidgetItem* descItem = _table->item(row, kColumnDescription);
    if (!nameItem || !valueItem || !descItem)
    {
      continue;
    }
    const QString paramId = nameItem->text();

    descItem->setText(ParamMetadata::shortDescription(paramId));

    // The value's text is metadata-dependent too - an enum's label, a
    // bitmask's bits, the units after a number - so it is rebuilt from the
    // raw value and wire type kept on the cell.
    const double value = valueItem->data(kRoleRawValue).toDouble();
    const quint8 paramType = static_cast<quint8>(valueItem->data(kRoleParamType).toUInt());
    valueItem->setText(ParameterEditDialog::displayValue(paramId, value, paramType));

    const ParamMetadata::Info* meta = ParamMetadata::info(paramId);
    const bool modified = meta && meta->hasDefault && !qFuzzyCompare(meta->defaultValue + 1.0, value + 1.0);
    QFont valueFont = valueItem->font();
    valueFont.setBold(modified);
    valueItem->setFont(valueFont);
    valueItem->setForeground(modified ? QBrush(QColor("#e08a00")) : QBrush());
  }

  _table->setSortingEnabled(sortingWasEnabled);
  applyFilter();  // the descriptions the filter matches against have changed
}

void ParameterViewerWindow::showMetadataStatus(const QString& text, const QString& detail, bool warning)
{
  _metadataLabel->setText(detail.isEmpty() ? text : QString("%1  -  %2").arg(text, detail));
  _metadataLabel->setStyleSheet(warning ? "color: #d8a13a;" : "color: #607d8b;");
  _metadataLabel->setToolTip(detail);
}

QString ParameterViewerWindow::typeName(quint8 paramType)
{
  // Matches mavftp_gui.py's _mav_param_type_to_string / MAV_PARAM_TYPE.
  switch (paramType)
  {
    case MAV_PARAM_TYPE_UINT8:
      return "UINT8";
    case MAV_PARAM_TYPE_INT8:
      return "INT8";
    case MAV_PARAM_TYPE_UINT16:
      return "UINT16";
    case MAV_PARAM_TYPE_INT16:
      return "INT16";
    case MAV_PARAM_TYPE_UINT32:
      return "UINT32";
    case MAV_PARAM_TYPE_INT32:
      return "INT32";
    case MAV_PARAM_TYPE_UINT64:
      return "UINT64";
    case MAV_PARAM_TYPE_INT64:
      return "INT64";
    case MAV_PARAM_TYPE_REAL32:
      return "FLOAT";
    case MAV_PARAM_TYPE_REAL64:
      return "DOUBLE";
    default:
      return "UNKNOWN";
  }
}

// _rowForName caches row indices, but clicking a header re-sorts the table
// and moves rows underneath it. Verify the cached index still holds the
// expected name and repair the cache when it doesn't.
int ParameterViewerWindow::rowForParam(const QString& paramId)
{
  auto it = _rowForName.constFind(paramId);
  if (it != _rowForName.constEnd())
  {
    const int cached = it.value();
    if (cached < _table->rowCount() && _table->item(cached, kColumnName) &&
        _table->item(cached, kColumnName)->text() == paramId)
    {
      return cached;
    }
  }

  for (int row = 0; row < _table->rowCount(); ++row)
  {
    const QTableWidgetItem* nameItem = _table->item(row, kColumnName);
    if (nameItem && nameItem->text() == paramId)
    {
      _rowForName.insert(paramId, row);
      return row;
    }
  }
  return -1;
}

void ParameterViewerWindow::onParamListEntryReceived(const QString& paramId, double value, quint8 paramType,
                                                       quint16 index, quint16 count)
{
  Q_UNUSED(index)

  if (count > 0 && (!_hasExpectedCount || count != _expectedCount))
  {
    _expectedCount = count;
    _hasExpectedCount = true;
    _progressBar->setRange(0, count);
  }

  const bool sortingWasEnabled = _table->isSortingEnabled();
  _table->setSortingEnabled(false);

  int row = rowForParam(paramId);
  if (row < 0)
  {
    row = _table->rowCount();
    _table->insertRow(row);
    _rowForName.insert(paramId, row);

    auto* nameItem = new QTableWidgetItem(paramId);
    nameItem->setFlags(nameItem->flags() & ~Qt::ItemIsEditable);
    _table->setItem(row, kColumnName, nameItem);

    auto* valueItem = new QTableWidgetItem();
    valueItem->setFlags(valueItem->flags() & ~Qt::ItemIsEditable);
    _table->setItem(row, kColumnValue, valueItem);

    auto* typeItem = new QTableWidgetItem();
    typeItem->setFlags(typeItem->flags() & ~Qt::ItemIsEditable);
    _table->setItem(row, kColumnType, typeItem);

    auto* descItem = new QTableWidgetItem(ParamMetadata::shortDescription(paramId));
    descItem->setFlags(descItem->flags() & ~Qt::ItemIsEditable);
    _table->setItem(row, kColumnDescription, descItem);
  }

  QTableWidgetItem* valueItem = _table->item(row, kColumnValue);
  // The wire type decides how an edited value must be encoded in the
  // PARAM_SET, and the raw value is what the editor dialog works on - keep
  // both on the cell rather than re-parsing its (enum/bitmask-decorated)
  // text.
  valueItem->setData(kRoleParamType, paramType);
  valueItem->setData(kRoleRawValue, value);
  // Shown QGC-style: the enum label, the set bitmask bits, or the plain
  // value with units - see ParameterEditDialog::displayValue().
  valueItem->setText(ParameterEditDialog::displayValue(paramId, value, paramType));

  // QGC highlights values that differ from the parameter's default.
  const ParamMetadata::Info* meta = ParamMetadata::info(paramId);
  const bool modified = meta && meta->hasDefault && !qFuzzyCompare(meta->defaultValue + 1.0, value + 1.0);
  QFont valueFont = valueItem->font();
  valueFont.setBold(modified);
  valueItem->setFont(valueFont);
  valueItem->setForeground(modified ? QBrush(QColor("#e08a00")) : QBrush());

  _table->item(row, kColumnType)->setText(typeName(paramType));

  _table->setSortingEnabled(sortingWasEnabled);

  _countLabel->setText(_hasExpectedCount ? QString("Parameters: %1/%2").arg(_rowForName.size()).arg(_expectedCount)
                                          : QString("Parameters: %1").arg(_rowForName.size()));
  if (_hasExpectedCount)
  {
    _progressBar->setValue(_rowForName.size());
  }

  applyFilter();
}

// Reveals write access once the parameter-count label has been clicked
// kEditUnlockClicks times - deliberately undiscoverable, since a mistyped
// parameter can make a vehicle unflyable.
bool ParameterViewerWindow::eventFilter(QObject* watched, QEvent* event)
{
  if (watched == _countLabel && event->type() == QEvent::MouseButtonRelease && !_editingEnabled)
  {
    const auto* mouseEvent = static_cast<QMouseEvent*>(event);
    if (mouseEvent->button() == Qt::LeftButton && ++_countLabelClicks >= kEditUnlockClicks)
    {
      enableEditing();
    }
  }
  return QWidget::eventFilter(watched, event);
}

void ParameterViewerWindow::enableEditing()
{
  // The click count only gets as far as the password prompt - the password
  // is what actually unlocks writing.
  bool entered = false;
  const QString password =
      QInputDialog::getText(this, "Parameter Editing", "Password:", QLineEdit::Password, QString(), &entered);
  if (!entered)
  {
    _countLabelClicks = 0;  // cancelled: start the click sequence over
    return;
  }
  if (password != kEditPassword)
  {
    _countLabelClicks = 0;
    QMessageBox::warning(this, "Parameter Editing", "Wrong password. Parameter editing stays disabled.");
    return;
  }

  _editingEnabled = true;

  setWindowTitle("Parameter Viewer - EDITING ENABLED");
  _countLabel->setStyleSheet("color: #c92b2b; font-weight: bold;");

  QMessageBox::warning(this, "Parameter Editing Enabled",
                        "Parameter editing is now enabled.\n\n"
                        "Double-click a parameter to open its editor: pick an enum value, tick bitmask bits, "
                        "or type a value. Saving writes it to the vehicle immediately (PARAM_SET) and the "
                        "table then shows the value the vehicle reports back.\n\n"
                        "Wrong values can make the vehicle unsafe to fly - change parameters only if you "
                        "know what they do.");
}

// Double-clicking a row always opens the parameter dialog; before edit mode
// is unlocked it is the read-only view (description, enum/bitmask meaning,
// limits), matching QGC's read-only display of a locked fact.
void ParameterViewerWindow::onCellActivated(int row, int column)
{
  Q_UNUSED(column)

  const QTableWidgetItem* nameItem = _table->item(row, kColumnName);
  const QTableWidgetItem* valueItem = _table->item(row, kColumnValue);
  if (!nameItem || !valueItem)
  {
    return;
  }

  const QString paramId = nameItem->text();
  const auto paramType = static_cast<quint8>(valueItem->data(kRoleParamType).toUInt());
  const double currentValue = valueItem->data(kRoleRawValue).toDouble();

  ParameterEditDialog dialog(paramId, currentValue, paramType, _editingEnabled, this);
  if (dialog.exec() != QDialog::Accepted || !_editingEnabled)
  {
    return;
  }

  const double newValue = dialog.newValue();
  if (qFuzzyCompare(newValue + 1.0, currentValue + 1.0))
  {
    return;
  }

  if (!_receiver->hasVehicle())
  {
    QMessageBox::warning(this, "Not Connected", "No vehicle is connected, so the parameter was not changed.");
    return;
  }

  _receiver->setParam(paramId, newValue, paramType);
  // Until the vehicle's PARAM_VALUE echo arrives (which rewrites the cell
  // through onParamListEntryReceived), the shown value is only requested,
  // not confirmed - mark it so. The read-back covers vehicles that clamp or
  // reject the value silently.
  _table->item(row, kColumnValue)
      ->setText(QString("%1 (pending)").arg(ParameterEditDialog::formatNumber(newValue, paramType)));
  _receiver->requestParam(paramId);
}

void ParameterViewerWindow::onFilterTextChanged(const QString&)
{
  applyFilter();
}

void ParameterViewerWindow::applyFilter()
{
  const QString filter = _filterEdit->text().trimmed();
  for (int row = 0; row < _table->rowCount(); ++row)
  {
    if (filter.isEmpty())
    {
      _table->setRowHidden(row, false);
      continue;
    }
    const bool matches = _table->item(row, kColumnName)->text().contains(filter, Qt::CaseInsensitive) ||
                          _table->item(row, kColumnDescription)->text().contains(filter, Qt::CaseInsensitive);
    _table->setRowHidden(row, !matches);
  }
}
