#include "vehicle_ui_window.h"

#include "advanced_window.h"
#include "flight_modes.h"
#include "mission_plan_panel.h"
#include "param_metadata.h"
#include "screen_scaling.h"
#include "ulog_replay_overlays.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QEvent>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QSlider>
#include <QSplitter>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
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
constexpr int kUiTickMs = 100;
constexpr int kRcTelemetryTimeoutMs = 2000;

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

  auto* windowLayout = new QVBoxLayout(this);
  windowLayout->setContentsMargins(0, 0, 0, 0);
  auto* content = new QWidget(this);
  content->setObjectName("replayContent");
  content->setStyleSheet(flightViewStyleSheet());
  windowLayout->addWidget(content);
  auto* outer = new QVBoxLayout(content);
  outer->setContentsMargins(0, 0, 0, 0);
  outer->setSpacing(0);

  auto* header = new QFrame(content);
  header->setObjectName("replayHeader");
  auto* headerLayout = new QHBoxLayout(header);
  headerLayout->setContentsMargins(8, 4, 8, 4);
  header->setFixedHeight(ScreenScaling::scaled(50));
  auto* preferencesButton = new QPushButton("Preferences", header);
  preferencesButton->setCheckable(true);
  headerLayout->addWidget(preferencesButton);
  _flightStatus = new ULogReplayStatus(header);
  _flightStatus->setAccessibleName("Live flight telemetry");
  headerLayout->addWidget(_flightStatus, 1);
  auto* commandsButton = new QPushButton("Commands", header);
  commandsButton->setCheckable(true);
  headerLayout->addWidget(commandsButton);
  auto* planButton = new QPushButton("Plan", header);
  planButton->setCheckable(true);
  headerLayout->addWidget(planButton);
  _view3dCheck = new QPushButton("3D", header);
  _view3dCheck->setCheckable(true);
  _view3dCheck->setToolTip("Switch between the flat map and the tilted 3D view. Right-drag to orbit in 3D.");
  headerLayout->addWidget(_view3dCheck);
  outer->addWidget(header);

  auto* middle = new QSplitter(Qt::Horizontal, content);
  middle->setChildrenCollapsible(false);
  _map = new ULogMapWidget(middle);
  _map->setScaleBarVisible(true);
  _map->setEmptyMessage("Waiting for vehicle position");
  middle->addWidget(_map);

  _hud = new ULogReplayHud(_map);
  _leftStick = new ULogStickWidget("Throttle / Yaw", false, _map);
  _rightStick = new ULogStickWidget("Pitch / Roll", true, _map);
  _rcPanel = new ULogReplayRcPanel(_map);
  _mapNotice = new QLabel(_map);
  _mapNotice->setObjectName("replayMapNotice");
  _mapNotice->setAttribute(Qt::WA_TransparentForMouseEvents);

  _messagePanel = new QFrame(_map);
  _messagePanel->setObjectName("replayMessagePanel");
  auto* messageLayout = new QVBoxLayout(_messagePanel);
  messageLayout->setContentsMargins(9, 6, 9, 6);
  messageLayout->setSpacing(4);
  auto* messageTitle = new QLabel("STATUSTEXT", _messagePanel);
  messageTitle->setObjectName("replayMessageTitle");
  messageLayout->addWidget(messageTitle);
  _messageList = new QListWidget(_messagePanel);
  _messageList->setObjectName("replayMessages");
  _messageList->setAccessibleName("Live flight messages");
  _messageList->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  _messageList->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
  _messageList->setWordWrap(true);
  _messageList->setTextElideMode(Qt::ElideNone);
  _messageList->setResizeMode(QListView::Adjust);
  messageLayout->addWidget(_messageList, 1);

  _mapTools = new QFrame(_map);
  _mapTools->setObjectName("replayTools");
  auto* tools = new QVBoxLayout(_mapTools);
  tools->setContentsMargins(3, 3, 3, 3);
  tools->setSpacing(2);
  auto* centreButton = makeFlightMapTool(_mapTools, FlightMapTool::Vehicle, "Vehicle", "Centre the map on the vehicle.");
  connect(centreButton, &QToolButton::clicked, _map, &ULogMapWidget::centreOnVehicle);
  tools->addWidget(centreButton);
  auto* trackButton = makeFlightMapTool(_mapTools, FlightMapTool::Track, "Track", "Fit the flown trail on the map.");
  connect(trackButton, &QToolButton::clicked, _map, &ULogMapWidget::zoomToTrack);
  tools->addWidget(trackButton);
  _measureButton = makeFlightMapTool(_mapTools, FlightMapTool::Measure, "Measure",
                                     "Click to measure a path or area. Double-click finishes, Esc clears.");
  _measureButton->setCheckable(true);
  tools->addWidget(_measureButton);
  _coordButton = makeFlightMapTool(_mapTools, FlightMapTool::Coordinates, "Coords",
                                   "Click for WGS-84 coordinates or a point on the trail. Double-click copies, Esc clears.");
  _coordButton->setCheckable(true);
  tools->addWidget(_coordButton);
  _mapTools->adjustSize();

  _preferences = new QScrollArea(_map);
  _preferences->setObjectName("replayPreferences");
  _preferences->setWidgetResizable(true);
  _preferences->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto* fields = new QWidget;
  fields->setObjectName("replayPreferenceFields");
  auto* preferences = new QFormLayout(fields);
  _mapSourceCombo = new QComboBox(fields);
  for (int i = ULogMapWidget::GoogleHybrid; i <= ULogMapWidget::AMapSatellite; ++i)
  {
    _mapSourceCombo->addItem(ULogMapWidget::mapSourceName(static_cast<ULogMapWidget::MapSource>(i)), i);
  }
  connect(_mapSourceCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          &VehicleUiWindow::onMapSourceChanged);
  preferences->addRow("Map source", _mapSourceCombo);

  _followCheck = new QCheckBox("Follow vehicle", fields);
  connect(_followCheck, &QCheckBox::toggled, _map, &ULogMapWidget::setFollowVehicle);
  preferences->addRow(_followCheck);
  _tiltLabel = new QLabel("Tilt", fields);
  _tiltSlider = new QSlider(Qt::Horizontal, fields);
  _tiltSlider->setRange(0, 70);
  _tiltSlider->setValue(55);
  preferences->addRow(_tiltLabel, _tiltSlider);
  _altScaleLabel = new QLabel("Altitude ×2.0", fields);
  _altScaleSlider = new QSlider(Qt::Horizontal, fields);
  _altScaleSlider->setRange(5, 100);
  _altScaleSlider->setValue(20);
  preferences->addRow(_altScaleLabel, _altScaleSlider);
  const auto updateViewMode = [this](bool enabled) {
    _map->setViewMode(enabled ? ULogMapWidget::Tilted3D : ULogMapWidget::Flat2D);
    _tiltLabel->setEnabled(enabled);
    _tiltSlider->setEnabled(enabled);
    _altScaleLabel->setEnabled(enabled);
    _altScaleSlider->setEnabled(enabled);
  };
  connect(_view3dCheck, &QPushButton::toggled, this, updateViewMode);
  connect(_view3dCheck, &QPushButton::toggled, this, &VehicleUiWindow::layoutOverlays);
  connect(_tiltSlider, &QSlider::valueChanged, _map, &ULogMapWidget::setTilt);
  connect(_map, &ULogMapWidget::tiltChanged, _tiltSlider, [this](double tilt) {
    const QSignalBlocker blocker(_tiltSlider);
    _tiltSlider->setValue(qRound(tilt));
  });
  connect(_altScaleSlider, &QSlider::valueChanged, this, [this](int value) {
    const double factor = value / 10.0;
    _map->setAltitudeScale(factor);
    _altScaleLabel->setText(QString("Altitude ×%1").arg(factor, 0, 'f', 1));
  });
  updateViewMode(false);
  _map->setTilt(_tiltSlider->value());
  _map->setAltitudeScale(_altScaleSlider->value() / 10.0);

  _showMessagesCheck = new QCheckBox("Show STATUSTEXT", fields);
  _showMessagesCheck->setChecked(true);
  connect(_showMessagesCheck, &QCheckBox::toggled, this, &VehicleUiWindow::layoutOverlays);
  preferences->addRow(_showMessagesCheck);
  _positionLabel = new QLabel("—", fields);
  _altitudeLabel = new QLabel("—", fields);
  _attitudeLabel = new QLabel("—", fields);
  _altitudeLabel->setWordWrap(true);
  _attitudeLabel->setWordWrap(true);
  preferences->addRow("Position", _positionLabel);
  preferences->addRow("Altitude", _altitudeLabel);
  preferences->addRow("Attitude", _attitudeLabel);
  _preferences->setWidget(fields);
  _preferences->hide();

  _commandPane = new QScrollArea(_map);
  _commandPane->setObjectName("replayPreferences");
  _commandPane->setWidgetResizable(true);
  _commandPane->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  _commandPane->hide();
  connect(preferencesButton, &QPushButton::toggled, this, [this, commandsButton](bool visible) {
    if (visible)
    {
      commandsButton->setChecked(false);
      _preferences->raise();
    }
    _preferences->setVisible(visible);
    layoutOverlays();
  });
  connect(commandsButton, &QPushButton::toggled, this, [this, preferencesButton](bool visible) {
    if (visible)
    {
      preferencesButton->setChecked(false);
      _commandPane->raise();
    }
    _commandPane->setVisible(visible);
    layoutOverlays();
  });

  auto* commandBox = new QWidget;
  commandBox->setObjectName("replayPreferenceFields");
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

  // --- mission --------------------------------------------------------
  // The plan itself lives in MissionPlanPanel, laid out after QGC's
  // PlanView: an editable item list, the commands a flight is built from,
  // .plan files, and the transfer to and from the vehicle.
  auto* missionBox = new QGroupBox("Mission", middle);
  auto* missionBoxLayout = new QVBoxLayout(missionBox);
  _missionPanel = new MissionPlanPanel(_receiver, missionBox);
  missionBoxLayout->addWidget(_missionPanel);
  missionBox->setObjectName("liveMission");
  missionBox->setMinimumWidth(ScreenScaling::scaled(340));
  middle->addWidget(missionBox);
  middle->setStretchFactor(0, 1);
  middle->setStretchFactor(1, 0);
  missionBox->hide();
  connect(planButton, &QPushButton::toggled, this, [this, missionBox](bool visible) {
    missionBox->setVisible(visible);
    if (!visible)
    {
      _missionAddButton->setChecked(false);
      _areaButton->setChecked(false);
    }
  });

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
  auto* joystickBox = new QGroupBox("Joystick", commandBox);
  auto* joystickLayout = new QVBoxLayout(joystickBox);

  // Which device, whether it is calibrated, and the switch that sends it.
  // Everything else - calibration, button actions, throttle mode, expo -
  // is on the setup page, as in QGC.
  _joystickStatusLabel = new QLabel(joystickBox);
  _joystickStatusLabel->setWordWrap(true);
  joystickLayout->addWidget(_joystickStatusLabel);

  auto* joystickRow = new QHBoxLayout;
  _joystickEnableCheck = new QCheckBox("Send sticks to the vehicle", joystickBox);
  connect(_joystickEnableCheck, &QCheckBox::clicked, _joystick, &Joystick::setEnabled);
  joystickRow->addWidget(_joystickEnableCheck, /*stretch=*/1);
  _joystickSetupButton = new QPushButton("Joystick setup...", joystickBox);
  _joystickSetupButton->setToolTip("Calibration, button actions and settings.");
  connect(_joystickSetupButton, &QPushButton::clicked, this, [this]() {
    if (!_joystickWindow)
    {
      _joystickWindow = new JoystickConfigWindow(_joystick, this);
      _joystickWindow->setVehicleArmed(_receiver->armed());
    }
    _joystickWindow->show();
    _joystickWindow->raise();
    _joystickWindow->activateWindow();
  });
  joystickRow->addWidget(_joystickSetupButton);
  joystickLayout->addLayout(joystickRow);

  // What the vehicle is being sent, or would be: -1000..1000 is what goes
  // on the wire, so the bar shows the number the vehicle will see.
  auto* axisGrid = new QGridLayout;
  static const char* kStickNames[kStickCount] = { "Roll", "Pitch", "Yaw", "Throttle" };
  for (int i = 0; i < kStickCount; ++i)
  {
    axisGrid->addWidget(new QLabel(kStickNames[i], joystickBox), i, 0);
    _axisBars[i] = new QProgressBar(joystickBox);
    _axisBars[i]->setRange(-1000, 1000);
    _axisBars[i]->setValue(0);
    _axisBars[i]->setFormat("%v");
    axisGrid->addWidget(_axisBars[i], i, 1);
  }
  axisGrid->setColumnStretch(1, 1);
  joystickLayout->addLayout(axisGrid);
  commandLayout->addWidget(joystickBox);
  _commandPane->setWidget(commandBox);
  outer->addWidget(middle, 1);

  auto* footer = new QFrame(content);
  footer->setObjectName("replayTransport");
  auto* footerLayout = new QHBoxLayout(footer);
  footerLayout->setContentsMargins(8, 5, 8, 5);
  _statusLabel = new QLabel("Waiting for a vehicle...", footer);
  footerLayout->addWidget(_statusLabel, 1);
  outer->addWidget(footer);

  connect(_joystick, &Joystick::activeJoystickChanged, this, &VehicleUiWindow::refreshJoystickPanel);
  connect(_joystick, &Joystick::settingsChanged, this, &VehicleUiWindow::refreshJoystickPanel);
  connect(_joystick, &Joystick::enabledChanged, this, &VehicleUiWindow::onJoystickEnabledChanged);
  connect(_joystick, &Joystick::axisValues, this, &VehicleUiWindow::onJoystickAxisValues);
  connect(_joystick, &Joystick::output, this, &VehicleUiWindow::onJoystickOutput);
  // Button actions. Arm and disarm go straight out, without the dialog the
  // Arm button shows: the button was given that job on purpose, as in QGC.
  connect(_joystick, &Joystick::armRequested, this, [this](bool arm) {
    _receiver->armDisarm(arm);
    setStatus(arm ? "Joystick: arm command sent." : "Joystick: disarm command sent.");
  });
  connect(_joystick, &Joystick::toggleArmRequested, this, [this]() {
    const bool arm = !_receiver->armed();
    _receiver->armDisarm(arm);
    setStatus(arm ? "Joystick: arm command sent." : "Joystick: disarm command sent.");
  });
  connect(_joystick, &Joystick::emergencyStopRequested, this, [this]() {
    // QGC's Vehicle::emergencyStop(): a forced disarm, motors stop now.
    _receiver->armDisarm(false, /*force=*/true);
    setStatus("Joystick: emergency stop sent.", "#ff5252");
  });
  connect(_joystick, &Joystick::flightModeRequested, this, &VehicleUiWindow::onJoystickFlightMode);

  connect(_receiver, &MavlinkReceiver::globalPositionUpdated, this, &VehicleUiWindow::onPositionUpdated);
  connect(_receiver, &MavlinkReceiver::attitudeUpdated, this, &VehicleUiWindow::onAttitudeUpdated);
  connect(_receiver, &MavlinkReceiver::vehicleStateChanged, this, &VehicleUiWindow::onVehicleStateChanged);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &VehicleUiWindow::updateControlEnabled);
  connect(_receiver, &MavlinkReceiver::commandAckReceived, this, &VehicleUiWindow::onCommandAck);
  connect(_receiver, &MavlinkReceiver::messageReceived, this, &VehicleUiWindow::onMavlinkMessage);
  connect(_receiver, &MavlinkReceiver::statusTextReceived, this, &VehicleUiWindow::onLiveStatusText);
  connect(_receiver, &MavlinkReceiver::paramValueReceived, this, &VehicleUiWindow::onRcParameter);
  // The altitudes shown for a mission depend on where home is, so the
  // list is rebuilt when the vehicle first reports it.
  connect(_receiver, &MavlinkReceiver::homePositionUpdated, this, &VehicleUiWindow::refreshMissionView);

  connect(_measureButton, &QToolButton::toggled, _map, &ULogMapWidget::setMeasureMode);
  // The map turns a tool off itself - on Esc, or when another tool takes
  // the left click - so the buttons follow it rather than only driving it.
  connect(_map, &ULogMapWidget::measureModeChanged, _measureButton, &QToolButton::setChecked);
  connect(_coordButton, &QToolButton::toggled, _map, &ULogMapWidget::setPointInfoMode);
  connect(_map, &ULogMapWidget::pointInfoModeChanged, _coordButton, &QToolButton::setChecked);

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
  refreshJoystickPanel();
  updateControlEnabled();
  onPositionUpdated();
  updateTelemetry();
  _map->installEventFilter(this);
  layoutOverlays();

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
    _map->setVehicle(0.0, 0.0, 0.0, 0.0, false);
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
  // The instrument panel refreshes on its UI timer. Keep the marker
  // pointed in the current direction between position reports.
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

  // The same modes are what joystick buttons can switch to.
  QStringList modeNames;
  for (int i = 0; i < _modeCombo->count(); ++i)
  {
    modeNames.append(_modeCombo->itemText(i));
  }
  _joystick->setFlightModes(modeNames);
}

void VehicleUiWindow::onTick()
{
  syncTelemetryTarget();
  updateTelemetry();
  requestRcParameters();
}

bool VehicleUiWindow::eventFilter(QObject* watched, QEvent* event)
{
  if (watched == _map && event->type() == QEvent::Resize)
  {
    layoutOverlays();
  }
  return QWidget::eventFilter(watched, event);
}

void VehicleUiWindow::layoutOverlays()
{
  constexpr int margin = 9;
  _mapTools->move(margin, 42);
  const bool showMessages = _showMessagesCheck->isChecked();
  const auto geometry = flightOverlayGeometry(_map, _mapTools, _rcPanel, showMessages);
  _hud->setGeometry(geometry.hud);
  _rcPanel->setGeometry(geometry.rcPanel);
  const bool showSticks = _haveStickDisplay && !geometry.leftStick.isEmpty();
  _leftStick->setVisible(showSticks);
  _rightStick->setVisible(showSticks);
  if (showSticks)
  {
    _leftStick->setGeometry(geometry.leftStick);
    _rightStick->setGeometry(geometry.rightStick);
  }
  _mapNotice->adjustSize();
  _mapNotice->move((_map->width() - _mapNotice->width()) / 2, margin);
  _mapNotice->setVisible(!_mapNotice->text().isEmpty());
  _messagePanel->setVisible(showMessages);
  if (showMessages)
  {
    const auto* scrollbar = _messageList->verticalScrollBar();
    const bool follow = geometry.messages.size() != _messagePanel->size() && scrollbar->value() == scrollbar->maximum();
    _messagePanel->setGeometry(geometry.messages);
    if (follow)
    {
      QTimer::singleShot(0, _messageList, &QListView::scrollToBottom);
    }
  }
  const int left = _mapTools->geometry().right() + margin;
  const int bottom = _map->height() - 18 - margin;
  for (auto* pane : { _preferences, _commandPane })
  {
    const QWidget* fields = pane->widget();
    const int width = std::min(336, _map->width() - left - margin);
    const int height = std::max(fields->sizeHint().height(), fields->heightForWidth(width - 2)) + 6;
    pane->setGeometry(left, 42, width, std::min(height, std::max(1, bottom - 42)));
  }
}

void VehicleUiWindow::syncTelemetryTarget()
{
  if (!_receiver->hasVehicle() ||
      (_targetSystem == _receiver->targetSystem() && _targetComponent == _receiver->targetComponent()))
  {
    return;
  }
  if (_targetSystem >= 0)
  {
    _messageList->clear();
  }
  _targetSystem = _receiver->targetSystem();
  _targetComponent = _receiver->targetComponent();
  _batteryId = -1;
  _batteryPercent = -1;
  _systemBatteryPercent = -1;
  _readyToArm = -1;
  _rcRssi = -1;
  _rcSampleAge.invalidate();
  _fullRcSample = false;
  _rcParameters.clear();
  _rcRequests.clear();
  _requestedRcParameters.clear();
  _rcLayoutDirty = true;
  if (_receiver->autopilotType() == MAV_AUTOPILOT_PX4)
  {
    _rcRequests = ParamMetadata::namesStartingWith("RC_MAP_");
    for (const QString& name : ParamMetadata::namesStartingWith("RC_"))
    {
      if (name.endsWith("_TH"))
      {
        _rcRequests.append(name);
      }
    }
  }
}

void VehicleUiWindow::onMavlinkMessage(const mavlink_message_t& message)
{
  if (!_receiver->hasVehicle() || message.sysid != _receiver->targetSystem())
  {
    return;
  }
  syncTelemetryTarget();
  if (message.msgid == MAVLINK_MSG_ID_BATTERY_STATUS)
  {
    mavlink_battery_status_t battery{};
    mavlink_msg_battery_status_decode(&message, &battery);
    const bool valid = battery.battery_remaining >= 0 && battery.battery_remaining <= 100;
    if (battery.id == _batteryId || (valid && (battery.id == 0 || _batteryId < 0)))
    {
      _batteryId = valid ? battery.id : -1;
      _batteryPercent = valid ? battery.battery_remaining : -1;
    }
  }
  else if (message.msgid == MAVLINK_MSG_ID_SYS_STATUS)
  {
    mavlink_sys_status_t status{};
    mavlink_msg_sys_status_decode(&message, &status);
    _systemBatteryPercent = status.battery_remaining >= 0 && status.battery_remaining <= 100
                              ? status.battery_remaining : -1;
    if (status.onboard_control_sensors_present & MAV_SYS_STATUS_PREARM_CHECK)
    {
      _readyToArm = (status.onboard_control_sensors_health & MAV_SYS_STATUS_PREARM_CHECK) != 0 ? 1 : 0;
    }
    else
    {
      _readyToArm = -1;
    }
  }
  else if (message.msgid == MAVLINK_MSG_ID_RC_CHANNELS && message.compid == _targetComponent)
  {
    mavlink_rc_channels_t channels{};
    mavlink_msg_rc_channels_decode(&message, &channels);
    _rcPwm = { channels.chan1_raw, channels.chan2_raw, channels.chan3_raw, channels.chan4_raw,
               channels.chan5_raw, channels.chan6_raw, channels.chan7_raw, channels.chan8_raw,
               channels.chan9_raw, channels.chan10_raw, channels.chan11_raw, channels.chan12_raw,
               channels.chan13_raw, channels.chan14_raw, channels.chan15_raw, channels.chan16_raw,
               channels.chan17_raw, channels.chan18_raw };
    const int count = std::min<int>(channels.chancount, _rcPwm.size());
    std::fill(_rcPwm.begin() + count, _rcPwm.end(), 0);
    _rcRssi = channels.rssi == UINT8_MAX ? -1 : channels.rssi;
    _fullRcSample = true;
    _rcSampleAge.restart();
    refreshRcPanel();
  }
  else if (message.msgid == MAVLINK_MSG_ID_RC_CHANNELS_RAW && message.compid == _targetComponent &&
           (!_fullRcSample || !_rcSampleAge.isValid() || _rcSampleAge.elapsed() >= kRcTelemetryTimeoutMs))
  {
    mavlink_rc_channels_raw_t channels{};
    mavlink_msg_rc_channels_raw_decode(&message, &channels);
    if (channels.port == 0)
    {
      _rcPwm = { channels.chan1_raw, channels.chan2_raw, channels.chan3_raw, channels.chan4_raw,
                 channels.chan5_raw, channels.chan6_raw, channels.chan7_raw, channels.chan8_raw };
      _rcRssi = channels.rssi == UINT8_MAX ? -1 : channels.rssi;
      _fullRcSample = false;
      _rcSampleAge.restart();
      refreshRcPanel();
    }
  }
}

void VehicleUiWindow::onLiveStatusText(const QString& text, quint8 severity)
{
  const auto* scrollbar = _messageList->verticalScrollBar();
  const bool follow = scrollbar->value() == scrollbar->maximum();
  const char level = severity <= MAV_SEVERITY_DEBUG ? static_cast<char>('0' + severity) : '?';
  auto* item = new QListWidgetItem(QString("%1  [%2]  %3").arg(QTime::currentTime().toString("HH:mm:ss"),
                                                                LogSource::MessageLog::levelName(level), text));
  item->setForeground(flightMessageColor(level));
  _messageList->addItem(item);
  if (_messageList->count() > 1000)
  {
    delete _messageList->takeItem(0);
  }
  if (follow)
  {
    _messageList->scrollToBottom();
  }
}

void VehicleUiWindow::onRcParameter(const QString& name, double value)
{
  if (!name.startsWith("RC_MAP_") && !_requestedRcParameters.contains(name))
  {
    return;
  }
  syncTelemetryTarget();
  const auto [it, inserted] = _rcParameters.try_emplace(name.toStdString(), value);
  if (!inserted && it->second == value)
  {
    return;
  }
  it->second = value;
  _rcLayoutDirty = true;
  if (name.startsWith("RC_MAP_") && name != "RC_MAP_FLTM_BTN" &&
      value >= 1 && value <= ULogRcInputLayout::ChannelCount && std::floor(value) == value)
  {
    const QString prefix = QString("RC%1_").arg(static_cast<int>(value));
    for (const QString& suffix : { QString("MIN"), QString("TRIM"), QString("MAX"), QString("REV") })
    {
      const QString calibration = prefix + suffix;
      if (!_requestedRcParameters.contains(calibration) && !_rcRequests.contains(calibration))
      {
        _rcRequests.append(calibration);
      }
    }
  }
}

void VehicleUiWindow::requestRcParameters()
{
  if (!isVisible())
  {
    return;
  }
  while (!_rcRequests.isEmpty())
  {
    const QString name = _rcRequests.takeFirst();
    if (!_requestedRcParameters.contains(name) &&
        _rcParameters.find(name.toStdString()) == _rcParameters.end())
    {
      _requestedRcParameters.insert(name);
      _receiver->requestParam(name);
      return;
    }
  }
}

void VehicleUiWindow::refreshRcPanel()
{
  if (_rcLayoutDirty)
  {
    _rcLayoutDirty = false;
    _rcLayout.configure(_rcParameters);
    _rcPanel->setControls(_rcLayout.controls());
    layoutOverlays();
  }
  const bool fresh = _rcSampleAge.isValid() && _rcSampleAge.elapsed() < kRcTelemetryTimeoutMs;
  std::vector<ULogReplayRcValue> values;
  values.reserve(_rcLayout.controls().size());
  std::array<double, kStickCount> axes{};
  std::array<bool, kStickCount> haveAxis{};
  const QString axisParameters[kStickCount] = { "RC_MAP_ROLL", "RC_MAP_PITCH", "RC_MAP_YAW", "RC_MAP_THROTTLE" };
  for (const auto& control : _rcLayout.controls())
  {
    const int pwm = _rcPwm[control.channel - 1];
    const bool present = fresh && pwm > 0 && pwm < UINT16_MAX;
    values.push_back(present ? _rcLayout.read(control, pwm) : ULogReplayRcValue{});
    if (present)
    {
      for (int i = 0; i < kStickCount; ++i)
      {
        if (control.parameter == axisParameters[i])
        {
          axes[i] = _rcLayout.normalized(control.channel, pwm);
          haveAxis[i] = true;
        }
      }
    }
  }
  _rcPanel->setValues(std::move(values));

  const bool haveLeft = haveAxis[Joystick::YawFunction] && haveAxis[Joystick::ThrottleFunction];
  const bool haveRight = haveAxis[Joystick::PitchFunction] && haveAxis[Joystick::RollFunction];
  const bool haveJoystick = _joystick->isOpen() && _joystick->calibrated();
  _leftStick->setValues(haveLeft ? axes[Joystick::YawFunction] : _joystickAxes[Joystick::YawFunction],
                        haveLeft ? axes[Joystick::ThrottleFunction] : _joystickAxes[Joystick::ThrottleFunction],
                        haveLeft || haveJoystick);
  _rightStick->setValues(haveRight ? axes[Joystick::RollFunction] : _joystickAxes[Joystick::RollFunction],
                         haveRight ? axes[Joystick::PitchFunction] : _joystickAxes[Joystick::PitchFunction],
                         haveRight || haveJoystick);
  const bool showSticks = haveLeft || haveRight || haveJoystick;
  if (showSticks != _haveStickDisplay)
  {
    _haveStickDisplay = showSticks;
    layoutOverlays();
  }
}

void VehicleUiWindow::updateTelemetry()
{
  ULogReplayState state;
  if (_receiver->hasGlobalPosition())
  {
    state.hasPosition = true;
    state.lat = _receiver->latitude();
    state.lon = _receiver->longitude();
    state.altitudeFromHome = true;
    state.relativeAltMeters = _receiver->altitudeRelative();
    _positionLabel->setText(QString("%1, %2").arg(state.lat, 0, 'f', 7).arg(state.lon, 0, 'f', 7));
    QString altitudeText = QString("%1 m rel  |  %2 m AMSL")
                               .arg(state.relativeAltMeters, 0, 'f', 1)
                               .arg(_receiver->altitudeAmsl(), 0, 'f', 1);
    if (_receiver->hasHomePosition())
    {
      altitudeText += QString("  (home %1 m)").arg(_receiver->homeAltitudeAmsl(), 0, 'f', 1);
      setFlightDistance(state, _receiver->homeLatitude(), _receiver->homeLongitude(), true);
    }
    else if (!_trail.isEmpty())
    {
      setFlightDistance(state, _trail.front().lat, _trail.front().lon, false);
    }
    _altitudeLabel->setText(altitudeText);
  }
  else
  {
    _positionLabel->setText("—");
    _altitudeLabel->setText("—");
  }
  if (_receiver->hasVfrHud())
  {
    state.groundSpeed = _receiver->groundSpeed();
    state.climbRate = _receiver->climbRate();
  }
  if (_receiver->hasAttitude())
  {
    constexpr double toDeg = 180.0 / M_PI;
    state.hasAttitude = true;
    state.rollDeg = _receiver->roll() * toDeg;
    state.pitchDeg = _receiver->pitch() * toDeg;
    state.yawDeg = _receiver->yaw() * toDeg;
    const double headingDeg = state.yawDeg < 0.0 ? state.yawDeg + 360.0 : state.yawDeg;
    _attitudeLabel->setText(QString("roll %1°  pitch %2°  hdg %3°")
                             .arg(state.rollDeg, 0, 'f', 1)
                             .arg(state.pitchDeg, 0, 'f', 1)
                             .arg(headingDeg, 0, 'f', 0));
  }
  if (_receiver->hasVehicleState())
  {
    state.hasMode = true;
    state.modeName = mavlinkFlightModeName(_receiver->autopilotType(), _receiver->customMode(), _receiver->baseMode());
    state.armed = _receiver->armed() ? 1 : 0;
    if (!_pendingModeName.isEmpty() && state.modeName == _pendingModeName)
    {
      setStatus(QString("Mode is now %1.").arg(state.modeName), "#2eb82e");
      _pendingModeName.clear();
    }
  }

  const auto& primaryGps = _receiver->gpsInfo(MavlinkReceiver::GpsRight);
  const auto& gps = primaryGps.received ? primaryGps : _receiver->gpsInfo(MavlinkReceiver::GpsLeft);
  if (gps.received)
  {
    state.gpsFixType = gps.fixType;
    state.satellites = gps.satellites == UINT8_MAX ? -1 : gps.satellites;
  }
  state.readyToArm = _readyToArm;
  const int battery = _batteryPercent >= 0 ? _batteryPercent : _systemBatteryPercent;
  if (battery >= 0)
  {
    state.batteryPercent = battery;
  }
  if (_rcSampleAge.isValid() && _rcSampleAge.elapsed() < kRcTelemetryTimeoutMs)
  {
    state.rcRssi = _rcRssi;
  }
  _hud->setState(state);
  _flightStatus->setState(state);
  refreshRcPanel();

  const QString notice = state.gpsFixType >= 0 && state.gpsFixType < 3 ? "No 3D GPS fix" : QString();
  if (_mapNotice->text() != notice)
  {
    _mapNotice->setText(notice);
    layoutOverlays();
  }
}

void VehicleUiWindow::updateControlEnabled()
{
  const bool haveVehicle = _receiver->hasVehicle();
  _setModeButton->setEnabled(haveVehicle);
  _armButton->setEnabled(haveVehicle && !_receiver->armed());
  _disarmButton->setEnabled(haveVehicle && _receiver->armed());
  _joystick->setVehicleAvailable(haveVehicle);
  // Rovers, boats and subs take reverse on the throttle, as QGC's firmware
  // plugins say: PX4 for rovers and subs, ArduPilot for all three.
  const quint8 type = _receiver->vehicleType();
  const bool apm = _receiver->autopilotType() == MAV_AUTOPILOT_ARDUPILOTMEGA;
  _joystick->setVehicleSupportsNegativeThrust(
      haveVehicle && (type == MAV_TYPE_GROUND_ROVER || type == MAV_TYPE_SUBMARINE ||
                      (apm && type == MAV_TYPE_SURFACE_BOAT)));
  if (_joystickWindow)
  {
    _joystickWindow->setVehicleArmed(haveVehicle && _receiver->armed());
  }
  refreshJoystickPanel();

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

void VehicleUiWindow::refreshJoystickPanel()
{
  QString status;
  if (!Joystick::available() || (!_joystick->isOpen() && !_joystick->errorString().isEmpty()))
  {
    // SDL's own words when it has any, rather than a blanket "not found":
    // on a fresh machine the reason is usually a permission or a driver,
    // and that is worth reading.
    status = _joystick->errorString();
  }
  else if (!_joystick->isOpen())
  {
    status = "No joystick or gamepad detected. Plug one in - it is picked up by itself.";
  }
  else
  {
    status = QString("%1 - %2").arg(_joystick->name(),
                                    _joystick->calibrated() ? "calibrated" : "requires calibration (Joystick setup)");
  }
  _joystickStatusLabel->setText(status);
  _joystickSetupButton->setEnabled(Joystick::available());

  const QSignalBlocker blocker(_joystickEnableCheck);
  _joystickEnableCheck->setChecked(_joystick->isEnabled());
  _joystickEnableCheck->setEnabled(_joystick->isEnabled() || _joystick->canEnable());
  if (!_joystick->isOpen() || !_joystick->calibrated())
  {
    _joystickEnableCheck->setToolTip("Calibrate the joystick first (Joystick setup).");
    for (QProgressBar* bar : _axisBars)
    {
      bar->setValue(0);
    }
  }
  else
  {
    _joystickEnableCheck->setToolTip("Streams the joystick as MANUAL_CONTROL.\n"
                                     "The vehicle only obeys it in a mode that accepts manual input,\n"
                                     "and PX4 needs COM_RC_IN_MODE set to accept a joystick.");
  }
}

void VehicleUiWindow::onJoystickAxisValues(float roll, float pitch, float yaw, float throttle)
{
  _joystickAxes = { roll, pitch, yaw, throttle };
  for (int i = 0; i < kStickCount; ++i)
  {
    _axisBars[i]->setValue(static_cast<int>(std::lround(_joystickAxes[i] * 1000.0f)));
  }
}

void VehicleUiWindow::onJoystickOutput(const Joystick::Output& output)
{
  if (!_receiver->hasVehicle())
  {
    return;
  }
  _receiver->sendJoystickData(output.roll, output.pitch, output.yaw, output.throttle, output.buttons,
                              output.buttons2, output.extensions);
  _receiver->sendJoystickAuxRcOverride(output.rcOverridePwm, output.rcOverrideEnabled, output.rcOverride);
}

void VehicleUiWindow::onJoystickEnabledChanged(bool enabled)
{
  if (!enabled)
  {
    // Hand any aux channels back to the vehicle's own RC now, rather than
    // leaving them held at their last value until the override times out.
    _receiver->sendJoystickAuxRcOverride({}, {}, /*useRcOverride=*/false);
  }
  refreshJoystickPanel();
}

void VehicleUiWindow::onJoystickFlightMode(const QString& mode)
{
  const int index = _modeCombo->findText(mode);
  if (index < 0 || !_receiver->hasVehicle())
  {
    return;
  }
  _receiver->setFlightMode(_modeCombo->itemData(index).toUInt());
  _pendingModeName = mode;
  setStatus(QString("Joystick: requested mode %1").arg(mode));
}
