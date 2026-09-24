#include "vehicle_ui_window.h"

#include "advanced_window.h"
#include "attitude_indicator.h"
#include "flight_modes.h"
#include "mission_plan_panel.h"
#include "screen_scaling.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>

#include <cmath>

namespace
{
// PX4 packs its flight mode into custom_mode as main mode in bits 16-23
// and sub mode in bits 24-31 (px4_custom_mode.h). These are the modes
// worth offering from a ground station; the rest are either transitional
// or entered by the vehicle itself.
struct Px4Mode
{
  const char* name;
  quint8 mainMode;
  quint8 subMode;
};

const Px4Mode kPx4Modes[] = {
  { "Manual", 1, 0 },      { "Altitude", 2, 0 },   { "Position", 3, 0 },      { "Hold (Loiter)", 4, 3 },
  { "Mission", 4, 4 },     { "Return (RTL)", 4, 5 }, { "Takeoff", 4, 2 },     { "Land", 4, 6 },
  { "Offboard", 6, 0 },    { "Stabilized", 7, 0 }, { "Acro", 5, 0 },
};

quint32 px4CustomMode(const Px4Mode& mode)
{
  return (static_cast<quint32>(mode.mainMode) << 16) | (static_cast<quint32>(mode.subMode) << 24);
}

// ArduCopter's custom_mode is a plain mode number, nothing packed. Only
// the ones worth commanding from the ground are listed.
struct ApmMode
{
  const char* name;
  quint32 customMode;
};

const ApmMode kApmModes[] = {
  { "Stabilize", 0 }, { "AltHold", 2 },  { "Loiter", 5 },  { "PosHold", 16 }, { "Auto", 3 },
  { "Guided", 4 },    { "RTL", 6 },      { "Land", 9 },    { "Brake", 17 },   { "Acro", 1 },
};

// Telemetry is read on a timer rather than on every message: the vehicle
// sends attitude at 50 Hz or more, and relabelling widgets that often is
// pure cost.
constexpr int kUiTickMs = 200;

// One MANUAL_CONTROL per joystick poll, i.e. 25 Hz - the rate QGC uses.
constexpr int kTrailMinMetres = 2.0;

// What a mission item's altitude is measured from. The number on the wire
// is meaningless without this: 120 in MAV_FRAME_GLOBAL is 120 m above sea
// level, which at a field 400 m up is 280 m off the ground.
bool frameIsRelativeToHome(quint8 frame)
{
  return frame == MAV_FRAME_GLOBAL_RELATIVE_ALT || frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
}

bool frameIsAboveTerrain(quint8 frame)
{
  return frame == MAV_FRAME_GLOBAL_TERRAIN_ALT || frame == MAV_FRAME_GLOBAL_TERRAIN_ALT_INT;
}

QString frameShortName(quint8 frame)
{
  if (frameIsRelativeToHome(frame))
  {
    return "rel";
  }
  if (frameIsAboveTerrain(frame))
  {
    return "AGL";
  }
  if (frame == MAV_FRAME_GLOBAL || frame == MAV_FRAME_GLOBAL_INT)
  {
    return "AMSL";
  }
  return QString("frame %1").arg(frame);
}
}  // namespace

VehicleUiWindow::VehicleUiWindow(MavlinkReceiver* receiver, QWidget* parent)
  : QWidget(parent), _receiver(receiver), _joystick(new Joystick(this))
{
  setWindowTitle("vehicle_ui");
  setWindowFlag(Qt::Window);

  auto* outer = new QVBoxLayout(this);

  // --- map, with its own small toolbar --------------------------------
  auto* mapToolbar = new QHBoxLayout;
  mapToolbar->addWidget(new QLabel("Map:", this));
  _mapSourceCombo = new QComboBox(this);
  for (int i = ULogMapWidget::GoogleHybrid; i <= ULogMapWidget::AMapSatellite; ++i)
  {
    _mapSourceCombo->addItem(ULogMapWidget::mapSourceName(static_cast<ULogMapWidget::MapSource>(i)), i);
  }
  connect(_mapSourceCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          &VehicleUiWindow::onMapSourceChanged);
  mapToolbar->addWidget(_mapSourceCombo);

  _followCheck = new QCheckBox("Follow vehicle", this);
  // Off to start with: the view stays where it is put, so panning or
  // zooming to look at something is not undone by the next position
  // report. "Centre on vehicle" is the way back.
  _followCheck->setChecked(false);
  mapToolbar->addWidget(_followCheck);

  _centreButton = new QPushButton("Centre on vehicle", this);
  mapToolbar->addWidget(_centreButton);

  // Measuring a distance and reading a coordinate are as useful in front
  // of a flying vehicle as they are over a log - how far the next leg is,
  // what the coordinates of that corner of the field are - so the map's
  // two tools are offered here exactly as the log viewer's Trajectory tab
  // offers them.
  _measureButton = new QPushButton("Measure", this);
  _measureButton->setCheckable(true);
  _measureButton->setToolTip("Click the map to lay out a path: each leg is labelled with its length,\n"
                             "and from three points on, the enclosed area is measured too.\n"
                             "Double-click finishes it; the next click starts a new one.\n"
                             "Right-click or Backspace undoes a point, Esc clears it.\n"
                             "Dragging still pans the map.");
  mapToolbar->addWidget(_measureButton);

  _coordButton = new QPushButton("Coordinates", this);
  _coordButton->setCheckable(true);
  _coordButton->setToolTip("Click the map to read out a position in WGS-84, the datum missions and\n"
                           "the vehicle's own position use.\n"
                           "Clicking on the flown trail reads that point of it, with its altitude\n"
                           "and how long ago it was flown.\n"
                           "Double-click copies the coordinates, right-click clears the pin, Esc leaves.");
  mapToolbar->addWidget(_coordButton);

  // The same tilted view the log viewer's replay uses: the tiles on a
  // ground plane seen from a tilted camera, with the vehicle lifted to
  // its altitude above its own shadow. Flying, that is what makes height
  // readable at all - on a top-down map a climb looks like nothing.
  _view3dCheck = new QCheckBox("3D", this);
  _view3dCheck->setToolTip("Tilt the map and lift the vehicle to its altitude.\n"
                           "Right-drag on the map changes the tilt and bearing;\n"
                           "click the compass to face north again.");
  mapToolbar->addWidget(_view3dCheck);

  _tiltLabel = new QLabel("Tilt:", this);
  mapToolbar->addWidget(_tiltLabel);
  _tiltSlider = new QSlider(Qt::Horizontal, this);
  _tiltSlider->setRange(0, 70);
  _tiltSlider->setValue(55);
  _tiltSlider->setFixedWidth(ScreenScaling::scaled(80));
  mapToolbar->addWidget(_tiltSlider);

  _altScaleLabel = new QLabel("Alt x2.0:", this);
  mapToolbar->addWidget(_altScaleLabel);
  _altScaleSlider = new QSlider(Qt::Horizontal, this);
  // Tenths of a factor: a 30 m climb over a 100 m course is a barely
  // visible bump at true scale.
  _altScaleSlider->setRange(5, 100);
  _altScaleSlider->setValue(20);
  _altScaleSlider->setFixedWidth(ScreenScaling::scaled(80));
  mapToolbar->addWidget(_altScaleSlider);

  _statusLabel = new QLabel("Waiting for a vehicle...", this);
  mapToolbar->addWidget(_statusLabel, /*stretch=*/1);
  outer->addLayout(mapToolbar);

  auto* middle = new QHBoxLayout;

  _map = new ULogMapWidget(this);
  _map->setFollowVehicle(_followCheck->isChecked());
  connect(_followCheck, &QCheckBox::toggled, _map, &ULogMapWidget::setFollowVehicle);
  connect(_centreButton, &QPushButton::clicked, _map, &ULogMapWidget::centreOnVehicle);

  connect(_view3dCheck, &QCheckBox::toggled, this, [this](bool on) {
    _map->setViewMode(on ? ULogMapWidget::Tilted3D : ULogMapWidget::Flat2D);
    // The tilt and exaggeration controls mean nothing flat, so they follow
    // the checkbox rather than sitting there enabled and inert.
    _tiltLabel->setEnabled(on);
    _tiltSlider->setEnabled(on);
    _altScaleLabel->setEnabled(on);
    _altScaleSlider->setEnabled(on);
  });
  connect(_tiltSlider, &QSlider::valueChanged, _map, [this](int value) { _map->setTilt(value); });
  connect(_altScaleSlider, &QSlider::valueChanged, this, [this](int value) {
    const double factor = value / 10.0;
    _map->setAltitudeScale(factor);
    _altScaleLabel->setText(QString("Alt x%1:").arg(factor, 0, 'f', 1));
  });
  _map->setTilt(_tiltSlider->value());
  _map->setAltitudeScale(_altScaleSlider->value() / 10.0);
  // Starts flat, so the controls start disabled with it.
  _tiltLabel->setEnabled(false);
  _tiltSlider->setEnabled(false);
  _altScaleLabel->setEnabled(false);
  _altScaleSlider->setEnabled(false);
  middle->addWidget(_map, /*stretch=*/1);

  // --- right-hand column: attitude, telemetry, commands, joystick -----
  auto* side = new QVBoxLayout;

  _attitude = new AttitudeIndicator(_receiver, this);
  auto* attitudeRow = new QHBoxLayout;
  attitudeRow->addStretch();
  attitudeRow->addWidget(_attitude);
  attitudeRow->addStretch();
  side->addLayout(attitudeRow);

  auto* telemetryBox = new QGroupBox("Telemetry", this);
  auto* telemetryForm = new QFormLayout(telemetryBox);
  _positionLabel = new QLabel("--", telemetryBox);
  _altitudeLabel = new QLabel("--", telemetryBox);
  _speedLabel = new QLabel("--", telemetryBox);
  _attitudeLabel = new QLabel("--", telemetryBox);
  _modeLabel = new QLabel("--", telemetryBox);
  _armedLabel = new QLabel("--", telemetryBox);
  telemetryForm->addRow("Position:", _positionLabel);
  telemetryForm->addRow("Altitude:", _altitudeLabel);
  telemetryForm->addRow("Speed:", _speedLabel);
  telemetryForm->addRow("Attitude:", _attitudeLabel);
  telemetryForm->addRow("Mode:", _modeLabel);
  telemetryForm->addRow("Armed:", _armedLabel);
  side->addWidget(telemetryBox);

  auto* commandBox = new QGroupBox("Commands", this);
  auto* commandLayout = new QVBoxLayout(commandBox);
  auto* modeRow = new QHBoxLayout;
  _modeCombo = new QComboBox(commandBox);
  modeRow->addWidget(_modeCombo, /*stretch=*/1);
  _setModeButton = new QPushButton("Set Mode", commandBox);
  connect(_setModeButton, &QPushButton::clicked, this, &VehicleUiWindow::onSetModeClicked);
  modeRow->addWidget(_setModeButton);
  commandLayout->addLayout(modeRow);

  auto* armRow = new QHBoxLayout;
  _armButton = new QPushButton("Arm", commandBox);
  // Arming spins the propellers. It gets the same red the log erase does,
  // and asks first.
  _armButton->setStyleSheet("QPushButton { background-color: #c62828; color: #ffffff; font-weight: bold; }"
                            "QPushButton:hover { background-color: #d63b3b; }"
                            "QPushButton:pressed { background-color: #a32020; }"
                            "QPushButton:disabled { background-color: #6b4141; color: #c8bcbc; }");
  connect(_armButton, &QPushButton::clicked, this, &VehicleUiWindow::onArmClicked);
  armRow->addWidget(_armButton);

  _disarmButton = new QPushButton("Disarm", commandBox);
  connect(_disarmButton, &QPushButton::clicked, this, &VehicleUiWindow::onDisarmClicked);
  armRow->addWidget(_disarmButton);
  commandLayout->addLayout(armRow);

  // The raw parameter tool, as a sub-window of this one: setting a
  // parameter is something done while looking at the vehicle, and it has
  // no business being a second thing to open from the main window.
  _advancedButton = new QPushButton("Advanced...", commandBox);
  _advancedButton->setToolTip("Read and write any parameter by name, with no metadata check.\n"
                              "Opens as a window of its own.");
  connect(_advancedButton, &QPushButton::clicked, this, &VehicleUiWindow::onAdvancedClicked);
  commandLayout->addWidget(_advancedButton);
  side->addWidget(commandBox);

  // --- mission --------------------------------------------------------
  // The plan itself lives in MissionPlanPanel, laid out after QGC's
  // PlanView: an editable item list, the commands a flight is built from,
  // .plan files, and the transfer to and from the vehicle.
  auto* missionBox = new QGroupBox("Mission", this);
  auto* missionBoxLayout = new QVBoxLayout(missionBox);
  _missionPanel = new MissionPlanPanel(_receiver, missionBox);
  missionBoxLayout->addWidget(_missionPanel);
  side->addWidget(missionBox, /*stretch=*/1);

  auto* mapToolRow = new QHBoxLayout;
  _missionAddButton = new QPushButton("Add on map", missionBox);
  _missionAddButton->setCheckable(true);
  _missionAddButton->setToolTip("Click the map to append a waypoint there.\n"
                                "Markers can be dragged to move a waypoint; Esc leaves the tool.");
  mapToolRow->addWidget(_missionAddButton);

  // The area the survey and structure-scan patterns are built over.
  _areaButton = new QPushButton("Area on map", missionBox);
  _areaButton->setCheckable(true);
  _areaButton->setToolTip("Click the map to draw the corners of an area:\n"
                          "the ground a survey covers, or a structure's footprint.\n"
                          "Right-click removes the last corner, Esc leaves the tool.");
  mapToolRow->addWidget(_areaButton);
  _areaClearButton = new QPushButton("Clear area", missionBox);
  connect(_areaClearButton, &QPushButton::clicked, _map, &ULogMapWidget::clearArea);
  mapToolRow->addWidget(_areaClearButton);
  missionBoxLayout->addLayout(mapToolRow);

  // --- joystick -------------------------------------------------------
  auto* joystickBox = new QGroupBox("Joystick", this);
  auto* joystickLayout = new QVBoxLayout(joystickBox);

  auto* deviceRow = new QHBoxLayout;
  _joystickCombo = new QComboBox(joystickBox);
  deviceRow->addWidget(_joystickCombo, /*stretch=*/1);
  _joystickRefreshButton = new QPushButton("Rescan", joystickBox);
  connect(_joystickRefreshButton, &QPushButton::clicked, this, &VehicleUiWindow::onRefreshJoysticks);
  deviceRow->addWidget(_joystickRefreshButton);
  joystickLayout->addLayout(deviceRow);

  _joystickStatusLabel = new QLabel(joystickBox);
  _joystickStatusLabel->setWordWrap(true);
  joystickLayout->addWidget(_joystickStatusLabel);

  // One row per stick: which hardware axis drives it, whether that axis is
  // reversed, and what the vehicle would be sent right now. The defaults
  // are the mode-2 gamepad layout; a stick that is wired differently is
  // remapped here rather than in code.
  auto* axisGrid = new QGridLayout;
  static const char* kAxisNames[Joystick::AxisCount] = { "Roll", "Pitch", "Yaw", "Throttle" };
  for (int i = 0; i < Joystick::AxisCount; ++i)
  {
    const auto axis = static_cast<Joystick::Axis>(i);
    axisGrid->addWidget(new QLabel(kAxisNames[i], joystickBox), i, 0);

    _axisCombos[i] = new QComboBox(joystickBox);
    _axisCombos[i]->setToolTip("Which of the joystick's own axes drives this stick.");
    connect(_axisCombos[i], QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, axis](int index) {
      _joystick->setMapping(axis, _axisCombos[axis]->itemData(index).toInt(), _axisInverts[axis]->isChecked());
    });
    axisGrid->addWidget(_axisCombos[i], i, 1);

    _axisInverts[i] = new QCheckBox("Inv", joystickBox);
    connect(_axisInverts[i], &QCheckBox::toggled, this, [this, axis](bool inverted) {
      _joystick->setMapping(axis, _joystick->mapping(axis).hardwareAxis, inverted);
    });
    axisGrid->addWidget(_axisInverts[i], i, 2);

    _axisBars[i] = new QProgressBar(joystickBox);
    // One scale for every stick: -1000..1000 is what goes on the wire, so
    // the bar shows the number the vehicle will actually see.
    _axisBars[i]->setRange(-1000, 1000);
    _axisBars[i]->setValue(0);
    _axisBars[i]->setFormat("%v");
    axisGrid->addWidget(_axisBars[i], i, 3);
  }
  axisGrid->setColumnStretch(3, 1);
  joystickLayout->addLayout(axisGrid);

  auto* tuningForm = new QFormLayout;
  _deadbandSpin = new QDoubleSpinBox(joystickBox);
  _deadbandSpin->setRange(0.0, 0.5);
  _deadbandSpin->setSingleStep(0.01);
  _deadbandSpin->setValue(_joystick->deadband());
  connect(_deadbandSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          [this](double v) { _joystick->setDeadband(v); });
  tuningForm->addRow("Deadband:", _deadbandSpin);

  _expoSpin = new QDoubleSpinBox(joystickBox);
  _expoSpin->setRange(0.0, 1.0);
  _expoSpin->setSingleStep(0.05);
  _expoSpin->setValue(_joystick->expo());
  connect(_expoSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
          [this](double v) { _joystick->setExpo(v); });
  tuningForm->addRow("Expo:", _expoSpin);
  joystickLayout->addLayout(tuningForm);

  _joystickEnableCheck = new QCheckBox("Send sticks to the vehicle", joystickBox);
  _joystickEnableCheck->setToolTip("Streams the joystick as MANUAL_CONTROL at 25 Hz.\n"
                                   "The vehicle only obeys it in a mode that accepts manual input,\n"
                                   "and PX4 needs COM_RC_IN_MODE set to accept a joystick.");
  joystickLayout->addWidget(_joystickEnableCheck);
  side->addWidget(joystickBox);

  side->addStretch();
  middle->addLayout(side);
  outer->addLayout(middle, /*stretch=*/1);

  connect(_joystickCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          &VehicleUiWindow::onJoystickSelected);
  connect(_joystick, &Joystick::axesChanged, this, &VehicleUiWindow::onJoystickAxes);
  connect(_joystick, &Joystick::deviceLost, this, [this]() {
    _joystickEnableCheck->setChecked(false);
    _joystickStatusLabel->setText("The joystick was unplugged.");
    onRefreshJoysticks();
  });

  connect(_receiver, &MavlinkReceiver::globalPositionUpdated, this, &VehicleUiWindow::onPositionUpdated);
  connect(_receiver, &MavlinkReceiver::attitudeUpdated, this, &VehicleUiWindow::onAttitudeUpdated);
  connect(_receiver, &MavlinkReceiver::vehicleStateChanged, this, &VehicleUiWindow::onVehicleStateChanged);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &VehicleUiWindow::updateControlEnabled);
  connect(_receiver, &MavlinkReceiver::commandAckReceived, this, &VehicleUiWindow::onCommandAck);
  // The altitudes shown for a mission depend on where home is, so the
  // list is rebuilt when the vehicle first reports it.
  connect(_receiver, &MavlinkReceiver::homePositionUpdated, this, &VehicleUiWindow::refreshMissionView);

  connect(_measureButton, &QPushButton::toggled, _map, &ULogMapWidget::setMeasureMode);
  // The map turns a tool off itself - on Esc, or when another tool takes
  // the left click - so the buttons follow it rather than only driving it.
  connect(_map, &ULogMapWidget::measureModeChanged, _measureButton, &QPushButton::setChecked);
  connect(_coordButton, &QPushButton::toggled, _map, &ULogMapWidget::setPointInfoMode);
  connect(_map, &ULogMapWidget::pointInfoModeChanged, _coordButton, &QPushButton::setChecked);

  connect(_missionAddButton, &QPushButton::toggled, _map, &ULogMapWidget::setMissionEditMode);
  connect(_map, &ULogMapWidget::missionEditModeChanged, _missionAddButton, &QPushButton::setChecked);
  connect(_map, &ULogMapWidget::missionPointRequested, _missionPanel, &MissionPlanPanel::addItemAt);
  connect(_map, &ULogMapWidget::missionPointMoved, _missionPanel, &MissionPlanPanel::moveItem);
  connect(_missionPanel, &MissionPlanPanel::missionChanged, this, &VehicleUiWindow::refreshMissionView);
  connect(_missionPanel, &MissionPlanPanel::currentIndexChanged, _map, &ULogMapWidget::setHighlightedMissionPoint);
  connect(_areaButton, &QPushButton::toggled, _map, &ULogMapWidget::setAreaEditMode);
  connect(_map, &ULogMapWidget::areaEditModeChanged, _areaButton, &QPushButton::setChecked);
  connect(_map, &ULogMapWidget::areaChanged, this, [this]() {
    // The map draws the area; the plan panel is what generates patterns
    // over it, so it gets the corners in the form its geometry wants.
    QVector<missionpattern::GeoPoint> area;
    for (const ULogMapMissionPoint& corner : _map->areaPoints())
    {
      area.append(missionpattern::GeoPoint{ corner.lat, corner.lon });
    }
    _missionPanel->setArea(area);
  });
  // A pattern with no area turns the tool on rather than just complaining.
  connect(_missionPanel, &MissionPlanPanel::areaRequested, this, [this]() { _areaButton->setChecked(true); });
  connect(_missionPanel, &MissionPlanPanel::statusMessage, this,
          [this](const QString& message, bool isError) { setStatus(message, isError ? "#ff5252" : QString()); });

  _tickTimer = new QTimer(this);
  connect(_tickTimer, &QTimer::timeout, this, &VehicleUiWindow::onTick);
  _tickTimer->start(kUiTickMs);

  populateModes();
  refreshMissionView();
  onRefreshJoysticks();
  updateControlEnabled();

  // As the main window: content laid out at its natural size and scaled to
  // fit the window, instead of a fixed 1180x720 that overflowed a smaller
  // screen. Measured here, at the end, once the layout is built.
  ScreenScaling::fitContentToWindow(this, 1180, 720);
}

void VehicleUiWindow::onMapSourceChanged(int index)
{
  if (index >= 0)
  {
    _map->setMapSource(static_cast<ULogMapWidget::MapSource>(_mapSourceCombo->itemData(index).toInt()));
  }
}

void VehicleUiWindow::onPositionUpdated()
{
  if (!_receiver->hasGlobalPosition())
  {
    return;
  }

  const double yaw = _receiver->hasAttitude() ? _receiver->yaw() * 180.0 / M_PI : _receiver->headingDeg();
  _map->setVehicle(_receiver->latitude(), _receiver->longitude(), _receiver->altitudeRelative(), yaw,
                   /*visible=*/true);

  // Breadcrumb trail. Points are only kept once the vehicle has actually
  // moved, so a vehicle sitting on the ground does not fill the track with
  // thousands of identical fixes.
  const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
  if (_trail.isEmpty())
  {
    _trailStartMs = nowMs;
  }
  bool keep = _trail.isEmpty();
  if (!keep)
  {
    const ULogGpsFix& last = _trail.last();
    // Rough metres, good enough to decide whether this is a new place.
    const double dLat = (_receiver->latitude() - last.lat) * 111132.0;
    const double dLon = (_receiver->longitude() - last.lon) * 111320.0 * std::cos(last.lat * M_PI / 180.0);
    keep = std::hypot(dLat, dLon) >= kTrailMinMetres;
  }
  if (keep)
  {
    ULogGpsFix fix;
    fix.lat = _receiver->latitude();
    fix.lon = _receiver->longitude();
    fix.altMeters = _receiver->altitudeRelative();
    fix.timeSec = (nowMs - _trailStartMs) / 1000.0;
    _trail.append(fix);
    // No refit: the trail grows with every few metres flown, and framing
    // it each time would pull the zoom and the centre away from wherever
    // they have been put. The first fix still frames itself, because a
    // map with no centre shows nothing; after that only "Follow vehicle"
    // and "Centre on vehicle" move the view.
    _map->setTrack(_trail, /*refit=*/false);
  }
}

void VehicleUiWindow::onAttitudeUpdated()
{
  // The attitude indicator repaints itself from the receiver; the map's
  // marker only has to be turned when there is a position to turn it at.
  if (_receiver->hasGlobalPosition())
  {
    _map->setVehicle(_receiver->latitude(), _receiver->longitude(), _receiver->altitudeRelative(),
                     _receiver->yaw() * 180.0 / M_PI, /*visible=*/true);
  }
}

void VehicleUiWindow::onVehicleStateChanged()
{
  populateModes();
  updateControlEnabled();
  updateTelemetry();
}

void VehicleUiWindow::populateModes()
{
  // The mode numbers are firmware-specific, so the list has to follow
  // whatever answered the heartbeat: PX4's packed main/sub modes mean
  // nothing to ArduPilot and vice versa. Until a vehicle says which it
  // is, PX4 is assumed - that is what this app is normally pointed at.
  const int autopilot = _receiver->hasVehicleState() ? _receiver->autopilotType() : MAV_AUTOPILOT_PX4;
  if (autopilot == _modeListAutopilot && _modeCombo->count() > 0)
  {
    return;
  }
  _modeListAutopilot = autopilot;

  const QSignalBlocker blocker(_modeCombo);
  _modeCombo->clear();
  if (autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA)
  {
    for (const ApmMode& mode : kApmModes)
    {
      _modeCombo->addItem(mode.name, mode.customMode);
    }
  }
  else
  {
    for (const Px4Mode& mode : kPx4Modes)
    {
      _modeCombo->addItem(mode.name, px4CustomMode(mode));
    }
  }
}

void VehicleUiWindow::onTick()
{
  updateTelemetry();
}

void VehicleUiWindow::updateTelemetry()
{
  if (_receiver->hasGlobalPosition())
  {
    _positionLabel->setText(
        QString("%1, %2").arg(_receiver->latitude(), 0, 'f', 7).arg(_receiver->longitude(), 0, 'f', 7));
    QString altitudeText = QString("%1 m rel  |  %2 m AMSL")
                               .arg(_receiver->altitudeRelative(), 0, 'f', 1)
                               .arg(_receiver->altitudeAmsl(), 0, 'f', 1);
    if (_receiver->hasHomePosition())
    {
      // The datum the "rel" figure and every relative waypoint share.
      altitudeText += QString("  (home %1 m)").arg(_receiver->homeAltitudeAmsl(), 0, 'f', 1);
    }
    _altitudeLabel->setText(altitudeText);
  }
  if (_receiver->hasVfrHud())
  {
    _speedLabel->setText(QString("%1 m/s  |  climb %2 m/s")
                             .arg(_receiver->groundSpeed(), 0, 'f', 1)
                             .arg(_receiver->climbRate(), 0, 'f', 1));
  }
  if (_receiver->hasAttitude())
  {
    const double toDeg = 180.0 / M_PI;
    double headingDeg = _receiver->yaw() * toDeg;
    if (headingDeg < 0.0)
    {
      headingDeg += 360.0;
    }
    _attitudeLabel->setText(QString("roll %1%4  pitch %2%4  hdg %3%4")
                                .arg(_receiver->roll() * toDeg, 0, 'f', 1)
                                .arg(_receiver->pitch() * toDeg, 0, 'f', 1)
                                .arg(headingDeg, 0, 'f', 0)
                                .arg(QChar(ushort(0x00B0))));
  }
  if (_receiver->hasVehicleState())
  {
    const QString mode = mavlinkFlightModeName(_receiver->autopilotType(), _receiver->customMode(),
                                               _receiver->baseMode());
    _modeLabel->setText(mode);
    // PX4 takes mode changes as a SET_MODE message, which it does not
    // acknowledge - the heartbeat coming back in the requested mode is
    // the only confirmation there is.
    if (!_pendingModeName.isEmpty() && mode == _pendingModeName)
    {
      setStatus(QString("Mode is now %1.").arg(mode), "#2eb82e");
      _pendingModeName.clear();
    }
    const bool armed = _receiver->armed();
    _armedLabel->setText(armed ? "ARMED" : "Disarmed");
    _armedLabel->setStyleSheet(armed ? "color: #ff5252; font-weight: bold;" : "color: #2eb82e;");
  }
}

void VehicleUiWindow::updateControlEnabled()
{
  const bool haveVehicle = _receiver->hasVehicle();
  _setModeButton->setEnabled(haveVehicle);
  _armButton->setEnabled(haveVehicle && !_receiver->armed());
  _disarmButton->setEnabled(haveVehicle && _receiver->armed());
  _joystickEnableCheck->setEnabled(haveVehicle && _joystick->isOpen());

  if (!haveVehicle)
  {
    setStatus("No vehicle - connect one from the main window.", "#e6c200");
  }
  else if (_statusLabel->text().startsWith("No vehicle"))
  {
    setStatus("Vehicle connected.", "#2eb82e");
  }
}

void VehicleUiWindow::setStatus(const QString& message, const QString& color)
{
  _statusLabel->setText(message);
  _statusLabel->setStyleSheet(color.isEmpty() ? QString() : QString("color: %1;").arg(color));
}

quint32 VehicleUiWindow::selectedCustomMode() const
{
  return _modeCombo->currentData().toUInt();
}

void VehicleUiWindow::onSetModeClicked()
{
  if (!_receiver->hasVehicle())
  {
    return;
  }
  _receiver->setFlightMode(selectedCustomMode());
  _pendingModeName = _modeCombo->currentText();
  setStatus(QString("Requested mode: %1").arg(_pendingModeName));
}

void VehicleUiWindow::onArmClicked()
{
  if (!_receiver->hasVehicle())
  {
    return;
  }
  // Arming a vehicle spins its propellers where it stands - always asked
  // for, never a single click.
  const auto answer =
      QMessageBox::warning(this, "Arm vehicle",
                           "This arms the vehicle: the propellers will spin.\n\n"
                           "Make sure the area around it is clear.\n\nArm now?",
                           QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
  if (answer != QMessageBox::Yes)
  {
    return;
  }
  _receiver->armDisarm(true);
  setStatus("Arm command sent.");
}

void VehicleUiWindow::onAdvancedClicked()
{
  if (!_advancedWindow)
  {
    _advancedWindow = new AdvancedWindow(_receiver, this);
    _advancedWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _advancedWindow->show();
  _advancedWindow->raise();
  _advancedWindow->activateWindow();
}

void VehicleUiWindow::onDisarmClicked()
{
  if (!_receiver->hasVehicle())
  {
    return;
  }
  _receiver->armDisarm(false);
  setStatus("Disarm command sent.");
}







void VehicleUiWindow::refreshMissionView()
{
  // The map draws whatever the plan panel holds; only items that have a
  // position of their own are drawable (a Return has none).
  QVector<ULogMapMissionPoint> points;
  const QVector<MissionItem>& mission = _missionPanel->mission();
  points.reserve(mission.size());
  for (int i = 0; i < mission.size(); ++i)
  {
    const MissionItem& item = mission[i];
    if (std::abs(item.latitude) > 1e-9 || std::abs(item.longitude) > 1e-9)
    {
      // The map draws heights above home, so an item stored above sea
      // level has to come down to that datum first.
      double relativeAltitude = item.altitude;
      if ((item.frame == MAV_FRAME_GLOBAL || item.frame == MAV_FRAME_GLOBAL_INT) && _receiver->hasHomePosition())
      {
        relativeAltitude = item.altitude - _receiver->homeAltitudeAmsl();
      }
      points.append(ULogMapMissionPoint{ item.latitude, item.longitude, relativeAltitude, QString::number(i + 1) });
    }
  }
  _map->setMissionPoints(points);
}

void VehicleUiWindow::onCommandAck(quint16 command, quint8 result)
{
  // Only the commands sent from here are worth reporting; the vehicle
  // acknowledges plenty of others (parameter and mission traffic among
  // them) that have nothing to do with this window.
  QString what;
  if (command == MAV_CMD_DO_SET_MODE)
  {
    what = "Set Mode";
  }
  else if (command == MAV_CMD_COMPONENT_ARM_DISARM)
  {
    what = "Arm/Disarm";
  }
  else
  {
    return;
  }

  if (result == MAV_RESULT_ACCEPTED)
  {
    setStatus(QString("%1 accepted.").arg(what), "#2eb82e");
    return;
  }

  QString reason;
  switch (result)
  {
    case MAV_RESULT_TEMPORARILY_REJECTED:
      reason = "temporarily rejected - the vehicle is busy or not ready";
      break;
    case MAV_RESULT_DENIED:
      reason = "denied - the vehicle refuses it in its current state";
      break;
    case MAV_RESULT_UNSUPPORTED:
      reason = "unsupported by this firmware";
      break;
    case MAV_RESULT_FAILED:
      reason = "failed - a pre-flight or mode check did not pass";
      break;
    default:
      reason = QString("result %1").arg(result);
      break;
  }
  setStatus(QString("%1 %2").arg(what, reason), "#ff5252");
}

void VehicleUiWindow::onRefreshJoysticks()
{
  const QSignalBlocker blocker(_joystickCombo);
  _joystickCombo->clear();

  if (!Joystick::available())
  {
    _joystickCombo->setEnabled(false);
    _joystickRefreshButton->setEnabled(false);
    _joystickStatusLabel->setText("This build has no joystick support: it was compiled without SDL2.");
    _joystickEnableCheck->setEnabled(false);
    return;
  }

  const QStringList devices = _joystick->devices();
  _joystickCombo->addItem("(none)", -1);
  for (int i = 0; i < devices.size(); ++i)
  {
    _joystickCombo->addItem(devices[i], i);
  }
  if (!devices.isEmpty())
  {
    _joystickStatusLabel->setText(QString("%1 joystick(s) found.").arg(devices.size()));
  }
  else
  {
    // SDL's own words when it has any, rather than a blanket "not found":
    // on a fresh machine the reason is usually a permission or a driver,
    // and that is worth reading.
    _joystickStatusLabel->setText(_joystick->errorString().isEmpty()
                                      ? "No joystick found. Plug one in and press Rescan."
                                      : _joystick->errorString());
  }
  updateControlEnabled();
}

void VehicleUiWindow::onJoystickSelected(int index)
{
  _joystickEnableCheck->setChecked(false);
  const int deviceIndex = _joystickCombo->itemData(index).toInt();
  if (deviceIndex < 0)
  {
    _joystick->close();
    _joystickStatusLabel->setText("No joystick selected.");
    updateControlEnabled();
    return;
  }

  if (!_joystick->open(deviceIndex))
  {
    _joystickStatusLabel->setText("Could not open that joystick.");
    updateControlEnabled();
    return;
  }
  _joystickStatusLabel->setText(QString("%1 - %2 axes, %3 buttons")
                                    .arg(_joystick->deviceName())
                                    .arg(_joystick->axisCount())
                                    .arg(_joystick->buttonCount()));
  populateAxisCombos();
  updateControlEnabled();
}

void VehicleUiWindow::populateAxisCombos()
{
  for (int i = 0; i < Joystick::AxisCount; ++i)
  {
    const auto axis = static_cast<Joystick::Axis>(i);
    const Joystick::AxisMapping mapping = _joystick->mapping(axis);

    const QSignalBlocker comboBlocker(_axisCombos[i]);
    const QSignalBlocker invertBlocker(_axisInverts[i]);
    _axisCombos[i]->clear();
    _axisCombos[i]->addItem("(none)", -1);
    for (int hardwareAxis = 0; hardwareAxis < _joystick->axisCount(); ++hardwareAxis)
    {
      _axisCombos[i]->addItem(QString("Axis %1").arg(hardwareAxis), hardwareAxis);
    }
    // A default mapping that this device does not have that many axes for
    // falls back to unmapped rather than reading a neighbouring stick.
    const int comboIndex = _axisCombos[i]->findData(mapping.hardwareAxis);
    _axisCombos[i]->setCurrentIndex(comboIndex >= 0 ? comboIndex : 0);
    if (comboIndex < 0)
    {
      _joystick->setMapping(axis, -1, mapping.reversed);
    }
    _axisInverts[i]->setChecked(mapping.reversed);
  }
}

void VehicleUiWindow::onJoystickAxes()
{
  const int roll = static_cast<int>(_joystick->value(Joystick::RollAxis) * 1000.0);
  const int pitch = static_cast<int>(_joystick->value(Joystick::PitchAxis) * 1000.0);
  const int yaw = static_cast<int>(_joystick->value(Joystick::YawAxis) * 1000.0);
  const int throttle = static_cast<int>(_joystick->value(Joystick::ThrottleAxis) * 1000.0);

  _axisBars[Joystick::RollAxis]->setValue(roll);
  _axisBars[Joystick::PitchAxis]->setValue(pitch);
  _axisBars[Joystick::YawAxis]->setValue(yaw);
  _axisBars[Joystick::ThrottleAxis]->setValue(throttle);

  if (_joystickEnableCheck->isChecked() && _receiver->hasVehicle())
  {
    // MANUAL_CONTROL's x is pitch and y is roll; throttle is one-sided.
    _receiver->sendManualControl(pitch, roll, throttle, yaw, _joystick->buttonBits());
  }
}
