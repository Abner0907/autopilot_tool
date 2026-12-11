#pragma once

#include <QVector>
#include <QWidget>
#include <QSet>

#include "joystick.h"
#include "mission_manager.h"
#include "mission_plan_panel.h"
#include "mavlink_receiver.h"
#include "ulog_map_widget.h"
#include "ulog_replay_track.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QListWidget;
class QFrame;
class QProgressBar;
class QPushButton;
class QScrollArea;
class QSlider;
class QTimer;
class QToolButton;
class AdvancedWindow;
class ULogReplayHud;
class ULogReplayRcPanel;
class ULogReplayStatus;
class ULogStickWidget;

// Live flight view: where the vehicle is, what attitude it is in, and the
// controls to fly it - the parts of QGroundControl's fly view this app has
// a use for.
//
//   map        the same slippy-map widget the log viewer draws tracks on
//              (Google or AMap tiles), following the vehicle's
//              GLOBAL_POSITION_INT with a breadcrumb trail behind it
//   attitude   the artificial horizon, from ATTITUDE
//   telemetry  altitude, speed, heading, armed state and flight mode
//   commands   arm/disarm and the PX4 flight modes
//   joystick   an attached gamepad, calibrated and set up as QGC does it
//              and streamed to the vehicle as MANUAL_CONTROL (see
//              joystick.h)
//
// It is deliberately behind the same gesture that unlocks the Advanced
// window: this is the only window in the app that can put a vehicle in the
// air, and it should not be reachable by wandering around the UI.
class VehicleUiWindow : public QWidget
{
  Q_OBJECT
public:
  explicit VehicleUiWindow(MavlinkReceiver* receiver, QWidget* parent = nullptr);

protected:
  bool eventFilter(QObject* watched, QEvent* event) override;

private slots:
  void onPositionUpdated();
  void onAttitudeUpdated();
  void onVehicleStateChanged();
  void refreshJoystickPanel();
  void onJoystickAxisValues(float roll, float pitch, float yaw, float throttle);
  void onJoystickOutput(const Joystick::Output& output);
  void onJoystickEnabledChanged(bool enabled);
  void onJoystickFlightMode(const QString& mode);
  void onArmClicked();
  // Opens the raw PARAM_SET window as a sub-window of this one.
  void onAdvancedClicked();
  void onDisarmClicked();
  void onSetModeClicked();

  // The vehicle's answer to a mode or arm command, so a refusal is seen.
  void onCommandAck(quint16 command, quint8 result);
  void onMapSourceChanged(int index);
  void onTick();

private:
  void updateTelemetry();
  void layoutOverlays();
  void onMavlinkMessage(const mavlink_message_t& message);
  void onLiveStatusText(const QString& text, quint8 severity);
  void onRcParameter(const QString& name, double value);
  void syncTelemetryTarget();
  void requestRcParameters();
  void refreshRcPanel();
  // Fills the mode list for whichever autopilot answered, since the mode
  // numbers mean different things on PX4 and ArduPilot.
  void populateModes();
  // Redraws the list and the map overlay from _mission.
  void refreshMissionView();
  void updateControlEnabled();
  void setStatus(const QString& message, const QString& color = QString());
  // The PX4 custom_mode value for the entry selected in the mode combo.
  quint32 selectedCustomMode() const;

  MavlinkReceiver* _receiver;
  Joystick* _joystick;

  ULogMapWidget* _map;
  ULogReplayHud* _hud;
  ULogReplayStatus* _flightStatus;
  ULogReplayRcPanel* _rcPanel;
  ULogStickWidget* _leftStick;
  ULogStickWidget* _rightStick;
  QFrame* _mapTools;
  QFrame* _messagePanel;
  QListWidget* _messageList;
  QLabel* _mapNotice;
  QScrollArea* _preferences;
  QScrollArea* _commandPane;
  QCheckBox* _showMessagesCheck;

  QComboBox* _mapSourceCombo;
  QCheckBox* _followCheck;
  // The map's two read-only tools, as the log viewer's Trajectory tab
  // offers them: measuring a distance or an area on the ground, and
  // reading a coordinate off it. Both are checkable and follow the map,
  // which turns them off on Esc and when another tool takes the click.
  QToolButton* _measureButton;
  QToolButton* _coordButton;
  // Tilted view: the same one the log viewer's replay offers, which is
  // where altitude becomes visible at all.
  QPushButton* _view3dCheck;
  QLabel* _tiltLabel;
  QSlider* _tiltSlider;
  QLabel* _altScaleLabel;
  QSlider* _altScaleSlider;

  QLabel* _positionLabel;
  QLabel* _altitudeLabel;
  QLabel* _attitudeLabel;
  QLabel* _statusLabel;

  QComboBox* _modeCombo;
  QPushButton* _setModeButton;
  QPushButton* _armButton;
  QPushButton* _disarmButton;

  // The plan and everything that acts on it.
  MissionPlanPanel* _missionPanel;
  QPushButton* _missionAddButton;
  QPushButton* _areaButton;
  QPushButton* _areaClearButton;

  QPushButton* _advancedButton;
  // Created on first use and kept, so the parameter history it has
  // collected survives closing and reopening it.
  AdvancedWindow* _advancedWindow = nullptr;

  QCheckBox* _joystickEnableCheck;
  QLabel* _joystickStatusLabel;
  QPushButton* _joystickSetupButton;
  // What each stick sends, in Joystick::AxisFunction order (roll, pitch,
  // yaw, throttle), on the wire's -1000..1000 scale.
  static constexpr int kStickCount = Joystick::ThrottleFunction + 1;
  QProgressBar* _axisBars[kStickCount];
  std::array<float, kStickCount> _joystickAxes{};
  // Calibration, buttons and settings - QGC's joystick setup page. Created
  // on first use.
  JoystickConfigWindow* _joystickWindow = nullptr;

  // The flight path so far, appended to as positions arrive so the map has
  // something to draw behind the vehicle.
  QVector<ULogGpsFix> _trail;
  QTimer* _tickTimer;
  // Mode asked for and not yet seen in a heartbeat. PX4 does not
  // acknowledge SET_MODE, so this is how the request is confirmed.
  QString _pendingModeName;
  // Autopilot the mode list was built for, so it is only rebuilt when the
  // vehicle turns out to be a different one.
  int _modeListAutopilot = -1;
  // Wall clock of the first fix, so the trail's times start at zero.
  qint64 _trailStartMs = 0;

  ULogRcInputLayout _rcLayout;
  std::map<std::string, double> _rcParameters;
  QStringList _rcRequests;
  QSet<QString> _requestedRcParameters;
  std::array<int, ULogRcInputLayout::ChannelCount> _rcPwm{};
  QElapsedTimer _rcSampleAge;
  bool _fullRcSample = false;
  bool _rcLayoutDirty = true;
  bool _haveStickDisplay = false;
  int _targetSystem = -1;
  int _targetComponent = -1;
  int _batteryId = -1;
  int _batteryPercent = -1;
  int _systemBatteryPercent = -1;
  int _rcRssi = -1;
  int _readyToArm = -1;
};
