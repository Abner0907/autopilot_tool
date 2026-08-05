#include "parameter_viewer_window.h"

#include "screen_scaling.h"
#include "param_metadata.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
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
}  // namespace

ParameterViewerWindow::ParameterViewerWindow(MavlinkReceiver* receiver, QWidget* parent)
  : QWidget(parent), _receiver(receiver)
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

  _countLabel = new QLabel("Parameters: 0", this);
  topRow->addWidget(_countLabel);
  layout->addLayout(topRow);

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

  connect(_receiver, &MavlinkReceiver::paramListEntryReceived, this,
          &ParameterViewerWindow::onParamListEntryReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, [this]() { _refreshButton->setEnabled(true); });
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

  _receiver->requestAllParams();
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

QString ParameterViewerWindow::formatValue(double value, quint8 paramType)
{
  // Value is already correctly decoded (via mavlink_param_union_t) by
  // MavlinkReceiver before it reaches here - this only controls display
  // formatting, not interpretation. Integer types print without a
  // fractional part; float/double keep enough precision to round-trip
  // typical PX4 gains (e.g. 0.005) without looking truncated.
  switch (paramType)
  {
    case MAV_PARAM_TYPE_UINT8:
    case MAV_PARAM_TYPE_INT8:
    case MAV_PARAM_TYPE_UINT16:
    case MAV_PARAM_TYPE_INT16:
    case MAV_PARAM_TYPE_UINT32:
    case MAV_PARAM_TYPE_INT32:
    case MAV_PARAM_TYPE_UINT64:
    case MAV_PARAM_TYPE_INT64:
      return QString::number(static_cast<qint64>(value));
    case MAV_PARAM_TYPE_REAL32:
    case MAV_PARAM_TYPE_REAL64:
    default:
      return QString::number(value, 'g', 6);
  }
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

  int row;
  auto it = _rowForName.find(paramId);
  if (it == _rowForName.end())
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
  else
  {
    row = it.value();
  }

  _table->item(row, kColumnValue)->setText(formatValue(value, paramType));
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
