#include "mission_plan_panel.h"

#include "screen_scaling.h"

#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QSpinBox>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace
{
enum Column
{
  ColumnSeq = 0,
  ColumnType,
  ColumnLatitude,
  ColumnLongitude,
  ColumnAltitude,      // above home - what a plan is written in
  ColumnAltitudeAmsl,  // above sea level - what the vehicle flies at
  ColumnHold,
  ColumnCount
};

QString commandName(quint16 command)
{
  switch (command)
  {
    case MAV_CMD_NAV_WAYPOINT: return "Waypoint";
    case MAV_CMD_NAV_TAKEOFF: return "Takeoff";
    case MAV_CMD_NAV_LAND: return "Land";
    case MAV_CMD_NAV_RETURN_TO_LAUNCH: return "Return";
    case MAV_CMD_NAV_LOITER_UNLIM: return "Loiter";
    case MAV_CMD_NAV_LOITER_TIME: return "Loiter (time)";
    case MAV_CMD_DO_CHANGE_SPEED: return "Change speed";
    case MAV_CMD_DO_SET_ROI_LOCATION: return "ROI";
    default: return QString("Command %1").arg(command);
  }
}

// Commands that fly to a place. The rest have no position to draw, drag
// or edit.
bool commandHasPosition(quint16 command)
{
  switch (command)
  {
    case MAV_CMD_NAV_WAYPOINT:
    case MAV_CMD_NAV_TAKEOFF:
    case MAV_CMD_NAV_LAND:
    case MAV_CMD_NAV_LOITER_UNLIM:
    case MAV_CMD_NAV_LOITER_TIME:
    case MAV_CMD_DO_SET_ROI_LOCATION:
      return true;
    default:
      return false;
  }
}

// Metres between two positions, flat-earth at the midpoint - the same
// approximation the map's measure tool uses, and plenty over a mission.
double distanceMetres(double lat1, double lon1, double lat2, double lon2)
{
  constexpr double kPi = 3.14159265358979323846;
  const double midLat = (lat1 + lat2) / 2.0 * kPi / 180.0;
  const double dLat = (lat2 - lat1) * 111132.0;
  const double dLon = (lon2 - lon1) * 111320.0 * std::cos(midLat);
  return std::hypot(dLat, dLon);
}
}  // namespace

MissionPlanPanel::MissionPlanPanel(MavlinkReceiver* receiver, QWidget* parent)
  : QWidget(parent), _receiver(receiver), _manager(new MissionManager(receiver, this))
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);

  // --- file row: a plan is a document, as it is in QGC ----------------
  auto* fileRow = new QHBoxLayout;
  auto* newButton = new QPushButton("New", this);
  connect(newButton, &QPushButton::clicked, this, &MissionPlanPanel::onNewPlan);
  fileRow->addWidget(newButton);
  auto* openButton = new QPushButton("Open...", this);
  openButton->setToolTip("Open a QGroundControl .plan file.");
  connect(openButton, &QPushButton::clicked, this, &MissionPlanPanel::onOpenPlan);
  fileRow->addWidget(openButton);
  auto* saveButton = new QPushButton("Save...", this);
  saveButton->setToolTip("Save as a QGroundControl .plan file, which QGC can open.");
  connect(saveButton, &QPushButton::clicked, this, &MissionPlanPanel::onSavePlan);
  fileRow->addWidget(saveButton);
  layout->addLayout(fileRow);

  // --- insert row: the commands a flight is built from ----------------
  auto* insertRow = new QHBoxLayout;
  _insertWaypointButton = new QPushButton("+ Waypoint", this);
  _insertWaypointButton->setToolTip("Add a waypoint after the selected item.\n"
                                    "Clicking the map adds one at that position instead.");
  connect(_insertWaypointButton, &QPushButton::clicked, this, &MissionPlanPanel::onInsertWaypoint);
  insertRow->addWidget(_insertWaypointButton);

  _insertTakeoffButton = new QPushButton("+ Takeoff", this);
  connect(_insertTakeoffButton, &QPushButton::clicked, this, &MissionPlanPanel::onInsertTakeoff);
  insertRow->addWidget(_insertTakeoffButton);

  _insertLandButton = new QPushButton("+ Land", this);
  connect(_insertLandButton, &QPushButton::clicked, this, &MissionPlanPanel::onInsertLand);
  insertRow->addWidget(_insertLandButton);

  _insertReturnButton = new QPushButton("+ Return", this);
  _insertReturnButton->setToolTip("Return to launch. It has no position of its own.");
  connect(_insertReturnButton, &QPushButton::clicked, this, &MissionPlanPanel::onInsertReturn);
  insertRow->addWidget(_insertReturnButton);
  layout->addLayout(insertRow);

  // The two patterns, as QGC's SurveyPlanCreator and
  // StructureScanPlanCreator offer them. Both work over an area drawn on
  // the map and expand into ordinary waypoints here.
  auto* patternRow = new QHBoxLayout;
  _surveyButton = new QPushButton("Survey...", this);
  _surveyButton->setToolTip("Cover the area drawn on the map with parallel lines.\n"
                            "Draw the area first with \"Area on map\".");
  connect(_surveyButton, &QPushButton::clicked, this, &MissionPlanPanel::onSurvey);
  patternRow->addWidget(_surveyButton);
  _structureScanButton = new QPushButton("Structure Scan...", this);
  _structureScanButton->setToolTip("Fly loops around the footprint drawn on the map, in layers.\n"
                                   "Draw the footprint first with \"Area on map\".");
  connect(_structureScanButton, &QPushButton::clicked, this, &MissionPlanPanel::onStructureScan);
  patternRow->addWidget(_structureScanButton);
  layout->addLayout(patternRow);

  auto* altitudeRow = new QHBoxLayout;
  altitudeRow->addWidget(new QLabel("New item altitude:", this));
  _defaultAltitudeSpin = new QDoubleSpinBox(this);
  _defaultAltitudeSpin->setRange(1.0, 1000.0);
  _defaultAltitudeSpin->setValue(20.0);
  _defaultAltitudeSpin->setSuffix(" m rel");
  _defaultAltitudeSpin->setToolTip("Altitude given to new items, above home.");
  altitudeRow->addWidget(_defaultAltitudeSpin);
  altitudeRow->addStretch();
  layout->addLayout(altitudeRow);

  // --- the plan itself ------------------------------------------------
  _table = new QTableWidget(0, ColumnCount, this);
  // Two altitude columns on purpose. A plan is written in metres above
  // home, which is what an operator thinks in and what the vehicle's
  // mission frame means; the vehicle's own telemetry and every altimeter
  // reading is above sea level. Showing only one of them means converting
  // in your head to check whether a mission will clear the ridge - so both
  // are here, and editing either sets the other.
  _table->setHorizontalHeaderLabels({ "#", "Type", "Latitude", "Longitude", "Alt (rel)", "AMSL", "Hold" });
  _table->horizontalHeader()->setSectionResizeMode(ColumnSeq, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(ColumnType, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(ColumnLatitude, QHeaderView::Stretch);
  _table->horizontalHeader()->setSectionResizeMode(ColumnLongitude, QHeaderView::Stretch);
  _table->horizontalHeader()->setSectionResizeMode(ColumnAltitude, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(ColumnAltitudeAmsl, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(ColumnHold, QHeaderView::ResizeToContents);
  _table->verticalHeader()->setVisible(false);
  _table->setSelectionBehavior(QAbstractItemView::SelectRows);
  _table->setSelectionMode(QAbstractItemView::SingleSelection);
  _table->setMinimumHeight(ScreenScaling::scaled(140));
  connect(_table, &QTableWidget::cellChanged, this, &MissionPlanPanel::onCellChanged);
  connect(_table, &QTableWidget::itemSelectionChanged, this, &MissionPlanPanel::onSelectionChanged);
  layout->addWidget(_table, /*stretch=*/1);

  auto* editRow = new QHBoxLayout;
  _upButton = new QPushButton(QString("Move %1").arg(QChar(ushort(0x2191))), this);
  connect(_upButton, &QPushButton::clicked, this, &MissionPlanPanel::onMoveUp);
  editRow->addWidget(_upButton);
  _downButton = new QPushButton(QString("Move %1").arg(QChar(ushort(0x2193))), this);
  connect(_downButton, &QPushButton::clicked, this, &MissionPlanPanel::onMoveDown);
  editRow->addWidget(_downButton);
  _deleteButton = new QPushButton("Delete", this);
  connect(_deleteButton, &QPushButton::clicked, this, &MissionPlanPanel::onDeleteItem);
  editRow->addWidget(_deleteButton);
  layout->addLayout(editRow);

  _statisticsLabel = new QLabel("Empty plan.", this);
  _statisticsLabel->setWordWrap(true);
  layout->addWidget(_statisticsLabel);

  // --- vehicle row: QGC's sync menu, as three plain buttons -----------
  auto* syncRow = new QHBoxLayout;
  _uploadButton = new QPushButton("Upload", this);
  _uploadButton->setToolTip("Write this plan to the vehicle, replacing the mission it holds.");
  connect(_uploadButton, &QPushButton::clicked, this, &MissionPlanPanel::onUpload);
  syncRow->addWidget(_uploadButton);
  _downloadButton = new QPushButton("Download", this);
  _downloadButton->setToolTip("Read the mission the vehicle is holding into this plan.");
  connect(_downloadButton, &QPushButton::clicked, this, &MissionPlanPanel::onDownload);
  syncRow->addWidget(_downloadButton);
  _clearVehicleButton = new QPushButton("Clear vehicle", this);
  _clearVehicleButton->setToolTip("Delete the mission on the vehicle. The plan here is kept.");
  connect(_clearVehicleButton, &QPushButton::clicked, this, &MissionPlanPanel::onClearVehicle);
  syncRow->addWidget(_clearVehicleButton);
  layout->addLayout(syncRow);

  connect(_manager, &MissionManager::progress, this,
          [this](const QString& message) { emit statusMessage(message, false); });
  connect(_manager, &MissionManager::failed, this,
          [this](const QString& error) { emit statusMessage(error, true); });
  connect(_manager, &MissionManager::uploaded, this, [this]() {
    emit statusMessage(QString("Mission uploaded: %1 item(s).").arg(_mission.size()), false);
  });
  connect(_manager, &MissionManager::cleared, this,
          [this]() { emit statusMessage("The vehicle's mission was cleared.", false); });
  connect(_manager, &MissionManager::downloaded, this, &MissionPlanPanel::onDownloaded);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &MissionPlanPanel::updateEnabledState);
  // Altitudes are shown against home, so the table is worth rebuilding
  // once the vehicle says where that is.
  connect(_receiver, &MavlinkReceiver::homePositionUpdated, this, &MissionPlanPanel::rebuildTable);

  rebuildTable();
  updateEnabledState();
}

int MissionPlanPanel::currentIndex() const
{
  return _table->currentRow();
}

bool MissionPlanPanel::defaultPosition(double* latitude, double* longitude) const
{
  // After the last item that has a position, so a plan grows from where
  // it left off rather than jumping to the vehicle.
  for (int i = _mission.size() - 1; i >= 0; --i)
  {
    if (commandHasPosition(_mission[i].command))
    {
      *latitude = _mission[i].latitude;
      *longitude = _mission[i].longitude;
      return true;
    }
  }
  if (_receiver->hasHomePosition())
  {
    *latitude = _receiver->homeLatitude();
    *longitude = _receiver->homeLongitude();
    return true;
  }
  if (_receiver->hasGlobalPosition())
  {
    *latitude = _receiver->latitude();
    *longitude = _receiver->longitude();
    return true;
  }
  return false;
}

void MissionPlanPanel::insertItem(const MissionItem& item)
{
  const int row = _table->currentRow();
  const int index = (row >= 0 && row < _mission.size()) ? row + 1 : _mission.size();
  _mission.insert(index, item);
  rebuildTable();
  _table->selectRow(index);
  emit missionChanged();
}

void MissionPlanPanel::addItemAt(double latitude, double longitude)
{
  MissionItem item;
  item.command = MAV_CMD_NAV_WAYPOINT;
  item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
  item.latitude = latitude;
  item.longitude = longitude;
  item.altitude = _defaultAltitudeSpin->value();
  insertItem(item);
  emit statusMessage(
      QString("Waypoint added at %1, %2").arg(latitude, 0, 'f', 7).arg(longitude, 0, 'f', 7), false);
}

void MissionPlanPanel::moveItem(int index, double latitude, double longitude)
{
  if (index < 0 || index >= _mission.size())
  {
    return;
  }
  _mission[index].latitude = latitude;
  _mission[index].longitude = longitude;
  rebuildTable();
  _table->selectRow(index);
  emit missionChanged();
}

void MissionPlanPanel::onInsertWaypoint()
{
  double latitude = 0.0;
  double longitude = 0.0;
  if (!defaultPosition(&latitude, &longitude))
  {
    emit statusMessage("Click the map to place the first waypoint - there is no position to put it at yet.", true);
    return;
  }
  MissionItem item;
  item.command = MAV_CMD_NAV_WAYPOINT;
  item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
  item.latitude = latitude;
  item.longitude = longitude;
  item.altitude = _defaultAltitudeSpin->value();
  insertItem(item);
}

void MissionPlanPanel::onInsertTakeoff()
{
  double latitude = 0.0;
  double longitude = 0.0;
  defaultPosition(&latitude, &longitude);
  MissionItem item;
  item.command = MAV_CMD_NAV_TAKEOFF;
  item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
  item.latitude = latitude;
  item.longitude = longitude;
  item.altitude = _defaultAltitudeSpin->value();
  insertItem(item);
}

void MissionPlanPanel::onInsertLand()
{
  double latitude = 0.0;
  double longitude = 0.0;
  defaultPosition(&latitude, &longitude);
  MissionItem item;
  item.command = MAV_CMD_NAV_LAND;
  item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
  item.latitude = latitude;
  item.longitude = longitude;
  item.altitude = 0.0;  // land ends on the ground, whatever the plan altitude is
  insertItem(item);
}

void MissionPlanPanel::onInsertReturn()
{
  MissionItem item;
  item.command = MAV_CMD_NAV_RETURN_TO_LAUNCH;
  item.frame = MAV_FRAME_MISSION;  // no position of its own
  insertItem(item);
}

void MissionPlanPanel::setArea(const QVector<missionpattern::GeoPoint>& area)
{
  _area = area;
}

void MissionPlanPanel::onSurvey()
{
  if (_area.size() < 3)
  {
    emit areaRequested();
    emit statusMessage("Draw the survey area on the map first - click at least three corners.", true);
    return;
  }

  QDialog dialog(this);
  dialog.setWindowTitle("Survey");
  auto* form = new QFormLayout(&dialog);

  auto* altitude = new QDoubleSpinBox(&dialog);
  altitude->setRange(1.0, 1000.0);
  altitude->setValue(_defaultAltitudeSpin->value());
  altitude->setSuffix(" m rel");
  form->addRow("Altitude:", altitude);

  auto* spacing = new QDoubleSpinBox(&dialog);
  spacing->setRange(1.0, 500.0);
  spacing->setValue(25.0);
  spacing->setSuffix(" m");
  spacing->setToolTip("Distance between the lines - the swath one pass covers.");
  form->addRow("Line spacing:", spacing);

  auto* angle = new QDoubleSpinBox(&dialog);
  angle->setRange(0.0, 359.0);
  angle->setValue(0.0);
  angle->setSuffix(QString(" %1").arg(QChar(ushort(0x00B0))));
  angle->setToolTip("Direction the lines run. 0 flies them west to east.");
  form->addRow("Grid angle:", angle);

  auto* turnaround = new QDoubleSpinBox(&dialog);
  turnaround->setRange(0.0, 200.0);
  turnaround->setValue(0.0);
  turnaround->setSuffix(" m");
  turnaround->setToolTip("Extra distance flown past the area at each end, so the\n"
                         "vehicle is straight and level before the next line.");
  form->addRow("Turnaround:", turnaround);

  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  form->addRow(buttons);
  if (dialog.exec() != QDialog::Accepted)
  {
    return;
  }

  missionpattern::SurveyParams params;
  params.altitude = altitude->value();
  params.lineSpacing = spacing->value();
  params.gridAngleDeg = angle->value();
  params.turnaroundDistance = turnaround->value();

  QString error;
  const QVector<MissionItem> generated = missionpattern::survey(_area, params, &error);
  if (generated.isEmpty())
  {
    QMessageBox::warning(this, "Survey", error);
    return;
  }

  // Appended, so a survey can follow a takeoff and be followed by a
  // landing - which is how QGC's plan creator builds one too.
  _mission += generated;
  rebuildTable();
  emit missionChanged();
  emit statusMessage(QString("Survey added: %1 waypoints over %2 lines.")
                         .arg(generated.size())
                         .arg(generated.size() / 2),
                     false);
}

void MissionPlanPanel::onStructureScan()
{
  if (_area.size() < 3)
  {
    emit areaRequested();
    emit statusMessage("Draw the structure's footprint on the map first - at least three corners.", true);
    return;
  }

  QDialog dialog(this);
  dialog.setWindowTitle("Structure Scan");
  auto* form = new QFormLayout(&dialog);

  auto* distance = new QDoubleSpinBox(&dialog);
  distance->setRange(1.0, 200.0);
  distance->setValue(15.0);
  distance->setSuffix(" m");
  distance->setToolTip("How far outside the footprint to fly.");
  form->addRow("Scan distance:", distance);

  auto* bottom = new QDoubleSpinBox(&dialog);
  bottom->setRange(1.0, 500.0);
  bottom->setValue(10.0);
  bottom->setSuffix(" m rel");
  form->addRow("Bottom layer:", bottom);

  auto* step = new QDoubleSpinBox(&dialog);
  step->setRange(1.0, 100.0);
  step->setValue(10.0);
  step->setSuffix(" m");
  form->addRow("Layer height:", step);

  auto* layers = new QSpinBox(&dialog);
  layers->setRange(1, 50);
  layers->setValue(3);
  form->addRow("Layers:", layers);

  auto* fromTop = new QCheckBox("Start from the top layer", &dialog);
  form->addRow(QString(), fromTop);

  auto* facing = new QCheckBox("Face the structure at each point", &dialog);
  facing->setChecked(true);
  facing->setToolTip("Sets each waypoint's yaw towards the middle of the footprint.");
  form->addRow(QString(), facing);

  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  form->addRow(buttons);
  if (dialog.exec() != QDialog::Accepted)
  {
    return;
  }

  missionpattern::StructureScanParams params;
  params.scanDistance = distance->value();
  params.bottomAltitude = bottom->value();
  params.layerHeight = step->value();
  params.layers = layers->value();
  params.startFromTop = fromTop->isChecked();
  params.pointAtStructure = facing->isChecked();

  QString error;
  const QVector<MissionItem> generated = missionpattern::structureScan(_area, params, &error);
  if (generated.isEmpty())
  {
    QMessageBox::warning(this, "Structure Scan", error);
    return;
  }

  _mission += generated;
  rebuildTable();
  emit missionChanged();
  emit statusMessage(
      QString("Structure scan added: %1 waypoints in %2 layer(s).").arg(generated.size()).arg(params.layers), false);
}

void MissionPlanPanel::onDeleteItem()
{
  const int row = _table->currentRow();
  if (row < 0 || row >= _mission.size())
  {
    return;
  }
  _mission.remove(row);
  rebuildTable();
  if (!_mission.isEmpty())
  {
    _table->selectRow(std::min(row, static_cast<int>(_mission.size()) - 1));
  }
  emit missionChanged();
}

void MissionPlanPanel::onMoveUp()
{
  const int row = _table->currentRow();
  if (row <= 0 || row >= _mission.size())
  {
    return;
  }
  std::swap(_mission[row], _mission[row - 1]);
  rebuildTable();
  _table->selectRow(row - 1);
  emit missionChanged();
}

void MissionPlanPanel::onMoveDown()
{
  const int row = _table->currentRow();
  if (row < 0 || row + 1 >= _mission.size())
  {
    return;
  }
  std::swap(_mission[row], _mission[row + 1]);
  rebuildTable();
  _table->selectRow(row + 1);
  emit missionChanged();
}

void MissionPlanPanel::onCellChanged(int row, int column)
{
  if (_rebuilding || row < 0 || row >= _mission.size())
  {
    return;
  }
  QTableWidgetItem* cell = _table->item(row, column);
  if (!cell)
  {
    return;
  }

  bool ok = false;
  const double value = cell->text().toDouble(&ok);
  if (!ok)
  {
    // Put the old value back rather than leaving a plan holding whatever
    // was typed.
    rebuildTable();
    emit statusMessage("That is not a number.", true);
    return;
  }

  switch (column)
  {
    case ColumnLatitude:
      _mission[row].latitude = value;
      break;
    case ColumnLongitude:
      _mission[row].longitude = value;
      break;
    case ColumnAltitude:
    {
      // Typed as metres above home; stored in whatever frame the item is
      // in, so an item downloaded in AMSL stays AMSL.
      const bool absoluteFrame =
          (_mission[row].frame == MAV_FRAME_GLOBAL || _mission[row].frame == MAV_FRAME_GLOBAL_INT);
      if (absoluteFrame)
      {
        if (!_receiver->hasHomePosition())
        {
          rebuildTable();
          emit statusMessage("This item is stored above sea level and there is no home position to convert with.",
                             true);
          return;
        }
        _mission[row].altitude = value + _receiver->homeAltitudeAmsl();
      }
      else
      {
        _mission[row].altitude = value;
      }
      break;
    }
    case ColumnAltitudeAmsl:
    {
      // The other way round: typed as sea level, stored in the item's
      // frame.
      const bool absoluteFrame =
          (_mission[row].frame == MAV_FRAME_GLOBAL || _mission[row].frame == MAV_FRAME_GLOBAL_INT);
      if (absoluteFrame)
      {
        _mission[row].altitude = value;
      }
      else
      {
        if (!_receiver->hasHomePosition())
        {
          rebuildTable();
          emit statusMessage("No home position yet, so a sea-level altitude cannot be turned into one above home.",
                             true);
          return;
        }
        _mission[row].altitude = value - _receiver->homeAltitudeAmsl();
      }
      break;
    }
    case ColumnHold:
      _mission[row].param1 = static_cast<float>(value);
      break;
    default:
      return;
  }
  if (column == ColumnAltitude || column == ColumnAltitudeAmsl)
  {
    // The two altitude columns are two views of one number.
    rebuildTable();
  }
  updateStatistics();
  emit missionChanged();
}

void MissionPlanPanel::onSelectionChanged()
{
  updateEnabledState();
  emit currentIndexChanged(_table->currentRow());
}

void MissionPlanPanel::rebuildTable()
{
  _rebuilding = true;
  const int previousRow = _table->currentRow();
  _table->setRowCount(_mission.size());

  for (int i = 0; i < _mission.size(); ++i)
  {
    const MissionItem& item = _mission[i];
    const bool positioned = commandHasPosition(item.command);

    auto* seq = new QTableWidgetItem(QString::number(i + 1));
    seq->setFlags(seq->flags() & ~Qt::ItemIsEditable);
    _table->setItem(i, ColumnSeq, seq);

    auto* type = new QTableWidgetItem(commandName(item.command));
    type->setFlags(type->flags() & ~Qt::ItemIsEditable);
    _table->setItem(i, ColumnType, type);

    auto* latitude = new QTableWidgetItem(positioned ? QString::number(item.latitude, 'f', 7) : QString("-"));
    auto* longitude = new QTableWidgetItem(positioned ? QString::number(item.longitude, 'f', 7) : QString("-"));
    if (!positioned)
    {
      latitude->setFlags(latitude->flags() & ~Qt::ItemIsEditable);
      longitude->setFlags(longitude->flags() & ~Qt::ItemIsEditable);
    }
    _table->setItem(i, ColumnLatitude, latitude);
    _table->setItem(i, ColumnLongitude, longitude);

    // The item's own altitude, converted into both datums. Which one the
    // number on the wire is in depends on the item's frame, so the
    // conversion runs from whichever it is.
    const bool absoluteFrame = (item.frame == MAV_FRAME_GLOBAL || item.frame == MAV_FRAME_GLOBAL_INT);
    const bool terrainFrame =
        (item.frame == MAV_FRAME_GLOBAL_TERRAIN_ALT || item.frame == MAV_FRAME_GLOBAL_TERRAIN_ALT_INT);
    const bool haveHome = _receiver->hasHomePosition();
    const double homeAmsl = haveHome ? _receiver->homeAltitudeAmsl() : 0.0;

    double relativeAltitude = item.altitude;
    double amslAltitude = item.altitude;
    if (absoluteFrame)
    {
      relativeAltitude = item.altitude - homeAmsl;
    }
    else
    {
      amslAltitude = item.altitude + homeAmsl;
    }

    auto* altitude = new QTableWidgetItem(
        (absoluteFrame && !haveHome) ? QString("-") : QString::number(relativeAltitude, 'f', 1));
    altitude->setToolTip(terrainFrame ? "Metres above the terrain (this item's frame is terrain-relative)."
                                      : "Metres above home. This is what the plan is written in and what is "
                                        "uploaded.");
    _table->setItem(i, ColumnAltitude, altitude);

    // Absolute height, so a waypoint can be read against the vehicle's own
    // altitude and against the ground it has to clear. It is derived, not
    // stored: without a home position there is nothing to derive it from.
    auto* amsl = new QTableWidgetItem(haveHome || absoluteFrame ? QString::number(amslAltitude, 'f', 1)
                                                                : QString("-"));
    if (haveHome || absoluteFrame)
    {
      amsl->setToolTip(QString("Metres above sea level%1. Editing this sets the altitude above home.")
                           .arg(haveHome ? QString(" (home is %1 m AMSL)").arg(homeAmsl, 0, 'f', 1) : QString()));
    }
    else
    {
      // Nothing to convert with yet, so it must not look editable.
      amsl->setFlags(amsl->flags() & ~Qt::ItemIsEditable);
      amsl->setToolTip("Waiting for the vehicle's home position - without it there is no sea-level datum.");
    }
    if (terrainFrame)
    {
      amsl->setText("-");
      amsl->setFlags(amsl->flags() & ~Qt::ItemIsEditable);
      amsl->setToolTip("This item is measured above the terrain, which has no fixed sea-level equivalent.");
    }
    _table->setItem(i, ColumnAltitudeAmsl, amsl);

    auto* hold = new QTableWidgetItem(QString::number(item.param1, 'f', 0));
    hold->setToolTip("Seconds to hold at this item (a waypoint's param1).");
    _table->setItem(i, ColumnHold, hold);
  }

  if (previousRow >= 0 && previousRow < _table->rowCount())
  {
    _table->selectRow(previousRow);
  }
  _rebuilding = false;
  updateStatistics();
  updateEnabledState();
}

double MissionPlanPanel::routeDistance() const
{
  double total = 0.0;
  int previous = -1;
  for (int i = 0; i < _mission.size(); ++i)
  {
    if (!commandHasPosition(_mission[i].command))
    {
      continue;
    }
    if (previous >= 0)
    {
      total += distanceMetres(_mission[previous].latitude, _mission[previous].longitude, _mission[i].latitude,
                              _mission[i].longitude);
    }
    previous = i;
  }
  return total;
}

void MissionPlanPanel::updateStatistics()
{
  if (_mission.isEmpty())
  {
    _statisticsLabel->setText("Empty plan. Click the map with \"Add on map\" on, or use + Waypoint.");
    return;
  }

  const double distance = routeDistance();
  double maxRelative = 0.0;
  for (const MissionItem& item : _mission)
  {
    const bool absoluteFrame = (item.frame == MAV_FRAME_GLOBAL || item.frame == MAV_FRAME_GLOBAL_INT);
    const double relative =
        absoluteFrame ? item.altitude - (_receiver->hasHomePosition() ? _receiver->homeAltitudeAmsl() : 0.0)
                      : item.altitude;
    maxRelative = std::max(maxRelative, relative);
  }

  QString text = QString("%1 item(s)  |  %2  |  max alt %3 m rel")
                     .arg(_mission.size())
                     .arg(distance < 1000.0 ? QString("%1 m").arg(distance, 0, 'f', 0)
                                            : QString("%1 km").arg(distance / 1000.0, 0, 'f', 2))
                     .arg(maxRelative, 0, 'f', 0);
  if (_receiver->hasHomePosition())
  {
    text += QString(" / %1 m AMSL").arg(maxRelative + _receiver->homeAltitudeAmsl(), 0, 'f', 0);
  }
  if (!_planPath.isEmpty())
  {
    text += QString("  |  %1").arg(QFileInfo(_planPath).fileName());
  }
  _statisticsLabel->setText(text);
}

void MissionPlanPanel::updateEnabledState()
{
  const bool haveVehicle = _receiver->hasVehicle();
  const int row = _table->currentRow();
  _uploadButton->setEnabled(haveVehicle);
  _downloadButton->setEnabled(haveVehicle);
  _clearVehicleButton->setEnabled(haveVehicle);
  _deleteButton->setEnabled(row >= 0);
  _upButton->setEnabled(row > 0);
  _downButton->setEnabled(row >= 0 && row + 1 < _mission.size());
}

void MissionPlanPanel::onNewPlan()
{
  if (!_mission.isEmpty())
  {
    const auto answer = QMessageBox::question(this, "New plan", "Discard the plan on screen and start a new one?",
                                              QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
    if (answer != QMessageBox::Yes)
    {
      return;
    }
  }
  _mission.clear();
  _planPath.clear();
  rebuildTable();
  emit missionChanged();
}

void MissionPlanPanel::onOpenPlan()
{
  const QString path =
      QFileDialog::getOpenFileName(this, "Open plan", _planPath, "Mission plans (*.plan);;All files (*)");
  if (path.isEmpty())
  {
    return;
  }

  missionplan::Plan plan;
  QString error;
  if (!missionplan::load(path, &plan, &error))
  {
    QMessageBox::warning(this, "Open Failed", error);
    return;
  }
  _mission = plan.items;
  _planPath = path;
  rebuildTable();
  emit missionChanged();
  emit statusMessage(QString("Opened %1: %2 item(s).").arg(QFileInfo(path).fileName()).arg(_mission.size()), false);
}

void MissionPlanPanel::onSavePlan()
{
  const QString suggested = _planPath.isEmpty() ? QString("mission.plan") : _planPath;
  const QString path = QFileDialog::getSaveFileName(this, "Save plan", suggested, "Mission plans (*.plan)");
  if (path.isEmpty())
  {
    return;
  }

  missionplan::Plan plan;
  plan.items = _mission;
  // The plan's home is the vehicle's if it has one, otherwise the first
  // item that has a position - QGC needs one to draw relative altitudes
  // against.
  if (_receiver->hasHomePosition())
  {
    plan.homeLatitude = _receiver->homeLatitude();
    plan.homeLongitude = _receiver->homeLongitude();
    plan.homeAltitude = _receiver->homeAltitudeAmsl();
    plan.hasHome = true;
  }
  else
  {
    double latitude = 0.0;
    double longitude = 0.0;
    if (defaultPosition(&latitude, &longitude))
    {
      plan.homeLatitude = latitude;
      plan.homeLongitude = longitude;
      plan.hasHome = true;
    }
  }

  QString error;
  if (!missionplan::save(plan, path, &error))
  {
    QMessageBox::warning(this, "Save Failed", error);
    return;
  }
  _planPath = path;
  updateStatistics();
  emit statusMessage(QString("Saved %1.").arg(QFileInfo(path).fileName()), false);
}

void MissionPlanPanel::onUpload()
{
  if (!_receiver->hasVehicle() || _manager->busy())
  {
    return;
  }
  if (_mission.isEmpty())
  {
    emit statusMessage("Nothing to upload - use Clear vehicle to delete the mission it holds.", true);
    return;
  }
  _manager->upload(_mission);
}

void MissionPlanPanel::onDownload()
{
  if (!_receiver->hasVehicle() || _manager->busy())
  {
    return;
  }
  _manager->download();
}

void MissionPlanPanel::onClearVehicle()
{
  if (!_receiver->hasVehicle() || _manager->busy())
  {
    return;
  }
  const auto answer =
      QMessageBox::warning(this, "Clear vehicle mission",
                           "This deletes the mission the vehicle is holding.\n\nThe plan on screen is kept.",
                           QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
  if (answer == QMessageBox::Yes)
  {
    _manager->clearVehicleMission();
  }
}

void MissionPlanPanel::onDownloaded(const QVector<MissionItem>& items)
{
  _mission = items;
  _planPath.clear();  // it came from the vehicle, not from a file
  rebuildTable();
  emit missionChanged();
  emit statusMessage(QString("Mission downloaded: %1 item(s).").arg(items.size()), false);
}
