#pragma once

#include <QElapsedTimer>
#include <QObject>
#include <QStringList>
#include <QTimer>
#include <QVector>
#include <QWidget>

#include <array>
#include <limits>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QGridLayout;
class QGroupBox;
class QLabel;
class QPushButton;
class QRadioButton;
class QSlider;
class QTabWidget;
class JoystickStickDisplay;
class JoystickValueBar;

// Gamepad/joystick input, done the way QGroundControl does it
// (src/Joystick/Joystick.cc, JoystickSDL.cc, Settings/JoystickSettings):
//
//   - the device is picked automatically - the one last used if it is
//     plugged in, otherwise the first one found - and re-picked when one is
//     plugged in or pulled out
//   - nothing is sent until the device has been calibrated with the
//     step-by-step wizard (JoystickCalibration below), which learns which
//     axis is which stick, its direction, endpoints, centre and deadband by
//     watching the user move each stick in turn
//   - axes go through QGC's _adjustRange(), then throttle smoothing, circle
//     correction and exponential, and out as MANUAL_CONTROL (plus its
//     pitch/roll extensions and aux axes, or RC_CHANNELS_OVERRIDE for the
//     aux axes)
//   - buttons can be given actions (arm, disarm, flight modes, ...); a
//     button combination is several buttons given the same action
//   - calibration, settings and button assignments are stored per device
//     name, so a second gamepad does not inherit the first one's calibration
//
// SDL2 is optional. Without it this class still exists and behaves as if no
// device is ever plugged in, so nothing above it needs an #ifdef.
class Joystick : public QObject
{
  Q_OBJECT
public:
  // SDL's axis range.
  static constexpr int AxisMin = -32768;
  static constexpr int AxisMax = 32767;

  // What an axis is used for. The order is QGC's AxisFunction_t (and its
  // calibration controller's StickFunction), which is also the order the
  // calibration wizard asks for the extension axes in.
  enum AxisFunction
  {
    RollFunction = 0,
    PitchFunction,
    YawFunction,
    ThrottleFunction,
    PitchExtensionFunction,
    RollExtensionFunction,
    AdditionalAxis1Function,
    AdditionalAxis2Function,
    AdditionalAxis3Function,
    AdditionalAxis4Function,
    AdditionalAxis5Function,
    AdditionalAxis6Function,
    AxisFunctionCount
  };
  static constexpr int AdditionalAxisCount = 6;
  static QString axisFunctionName(AxisFunction function);

  struct AxisCalibration
  {
    int min = AxisMin;
    int max = AxisMax;
    int center = 0;
    int deadband = 0;
    bool reversed = false;
  };

  // QGC's JoystickSettings facts, minus the button repeat rate: none of the
  // actions offered here can repeat (in QGC only camera zoom and focus do).
  struct Settings
  {
    bool calibrated = false;
    int transmitterMode = 2;  // 1-4, only decides what the wizard draws
    bool throttleModeCenterZero = false;
    bool throttleSmoothing = false;  // spring-loaded throttle accumulates
    bool negativeThrust = false;
    double exponentialPct = 0.0;  // 0-50
    bool circleCorrection = false;
    double axisFrequencyHz = 25.0;  // 0.25-200
    bool useDeadband = true;
    bool enablePitchExtension = false;
    bool enableRollExtension = false;
    // Where the additional axes go: false = MANUAL_CONTROL aux1-6,
    // true = RC_CHANNELS_OVERRIDE channels 5-10.
    bool additionalAxesRcOverride = false;
    bool enableAdditionalAxis[AdditionalAxisCount] = {};
  };

  // One axis-rate tick, ready for the wire. Matches the arguments QGC's
  // Vehicle::sendJoystickDataThreadSafe and
  // sendJoystickAuxRcOverrideThreadSafe take.
  struct Output
  {
    static constexpr float kNotSent = std::numeric_limits<float>::quiet_NaN();

    float roll = 0.0f;   // -1..1
    float pitch = 0.0f;  // -1..1, stick forward is positive
    float yaw = 0.0f;    // -1..1
    float throttle = 0.0f;  // 0..1, or -1..1 with centre-zero negative thrust
    quint16 buttons = 0;   // buttons 0-15
    quint16 buttons2 = 0;  // buttons 16-31
    // MANUAL_CONTROL's extension fields in wire order: s (pitch extension),
    // t (roll extension), aux1-6. NaN = not sent.
    std::array<float, 8> extensions = { kNotSent, kNotSent, kNotSent, kNotSent,
                                        kNotSent, kNotSent, kNotSent, kNotSent };
    // RC_CHANNELS_OVERRIDE channels 5-10 in PWM, used when rcOverride is set.
    std::array<quint16, AdditionalAxisCount> rcOverridePwm = {};
    std::array<bool, AdditionalAxisCount> rcOverrideEnabled = {};
    bool rcOverride = false;
  };

  explicit Joystick(QObject* parent = nullptr);
  ~Joystick() override;

  // False when the build has no SDL, i.e. no joystick can ever be opened.
  static bool available();
  // Why no device could be listed or opened, straight from SDL. Empty when
  // nothing has gone wrong.
  QString errorString() const { return _errorString; }

  // --- device (QGC's JoystickManager) ---------------------------------
  QStringList availableJoysticks() const { return _availableNames; }
  // Makes the named device the active one, remembered for next time.
  void setActiveJoystick(const QString& name);
  bool isOpen() const { return _handle != nullptr; }
  QString name() const { return _name; }
  int axisCount() const { return _axisCount; }
  // Buttons plus four per hat, the hat directions numbered after the
  // buttons, as QGC counts them.
  int buttonCount() const { return _totalButtonCount; }

  // --- settings and calibration ---------------------------------------
  const Settings& settings() const { return _settings; }
  // Stores the new settings. Turning an extension or additional axis on or
  // off clears the calibration, as in QGC: the wizard has to find that axis.
  void setSettings(const Settings& settings);
  bool calibrated() const { return _settings.calibrated; }
  AxisCalibration axisCalibration(int axis) const;
  // -1 when no axis is assigned.
  int axisForFunction(AxisFunction function) const { return _functionAxis[function]; }
  // Whether the wizard should ask for this function at all.
  bool functionEnabled(AxisFunction function) const;
  // What the calibration wizard found. Marks the device calibrated.
  void applyCalibration(const QVector<AxisCalibration>& calibration,
                        const std::array<int, AxisFunctionCount>& functionAxis, int transmitterMode);

  // QGC's _adjustRange(): a raw value through its calibration to -1..1.
  static float adjustRange(int value, const AxisCalibration& calibration, bool withDeadband);
  static quint16 adjustRangeToRcOverridePwm(int value, const AxisCalibration& calibration, bool withDeadband);

  // --- buttons --------------------------------------------------------
  static QString buttonActionNone();
  // Every action a button can be given: the fixed ones, the vehicle's
  // flight modes, and any action already assigned that is not otherwise
  // on offer (a flight mode of a vehicle that is not connected).
  QStringList assignableActions() const;
  // The current vehicle's flight modes, which become button actions.
  void setFlightModes(const QStringList& modes);
  QString buttonAction(int button) const;
  void setButtonAction(int button, const QString& action);
  bool buttonPressed(int button) const;

  // --- streaming ------------------------------------------------------
  // QGC's "Enable" checkbox. Refused unless calibrated and a vehicle is
  // connected. enabledChanged() also fires when canEnable() may have
  // changed.
  bool isEnabled() const { return _enabled; }
  bool canEnable() const;
  void setEnabled(bool enabled);
  // A vehicle to send to. Losing it turns streaming off, so it does not
  // resume by itself against whatever connects next.
  void setVehicleAvailable(bool available);
  // Whether the vehicle takes negative thrust (rovers, boats, subs): only
  // then does the "Negative Thrust" setting do anything.
  void setVehicleSupportsNegativeThrust(bool supported);
  bool vehicleSupportsNegativeThrust() const { return _vehicleSupportsNegativeThrust; }
  // Calibration in progress: raw values only, nothing sent and no button
  // acts - QGC's PollingForConfiguration.
  void setConfiguring(bool configuring);

signals:
  void availableJoysticksChanged();
  // A device was opened or closed, or the active one changed.
  void activeJoystickChanged();
  void settingsChanged();
  void buttonActionsChanged();
  void enabledChanged(bool enabled);

  // Raw axis values at the axis rate, whether or not anything is sent -
  // what the calibration wizard and the axis monitor read.
  void rawAxesChanged(const QVector<int>& values);
  void rawButtonChanged(int button, bool pressed);
  // The processed sticks at the axis rate, once calibrated - for display,
  // sent or not.
  void axisValues(float roll, float pitch, float yaw, float throttle);
  // What to send, at the axis rate, only while enabled.
  void output(const Joystick::Output& output);

  // Button actions.
  void armRequested(bool arm);
  void toggleArmRequested();
  void emergencyStopRequested();
  void flightModeRequested(const QString& mode);

private slots:
  void poll();
  void axisTick();
  void scanDevices();

private:
  enum ButtonEvent
  {
    ButtonEventUpTransition,
    ButtonEventDownTransition,
    ButtonEventRepeat,
    ButtonEventNone
  };

  bool open(int deviceIndex);
  void close();
  void loadSettings();
  void saveSettings() const;
  QString settingsGroup() const;
  bool active() const { return _enabled && _settings.calibrated && !_configuring; }

  int readAxis(int axis) const;
  bool readButton(int button) const;
  void updateButtonEventStates();
  void handleButtons();
  void handleAxes();
  void executeButtonAction(const QString& action);
  void restartPolling();

  // Buttons are polled fast; axes go out on a timer of their own at
  // exactly the axis rate, which checking "is it time yet" on each button
  // poll would keep missing by a poll.
  QTimer _pollTimer;
  QTimer _axisTimer;
  QTimer _scanTimer;
  QElapsedTimer _axisElapsed;

  QStringList _availableNames;
  QVector<int> _availableDeviceIndex;  // SDL device index for each name
  QString _activeName;                 // the device asked for, remembered
  QString _errorString;

  QString _name;
  int _axisCount = 0;
  int _rawButtonCount = 0;
  int _hatCount = 0;
  int _totalButtonCount = 0;

  Settings _settings;
  QVector<AxisCalibration> _calibration;
  std::array<int, AxisFunctionCount> _functionAxis;
  QStringList _buttonActions;  // per button, empty = none
  QStringList _flightModes;
  QVector<ButtonEvent> _buttonEvents;
  QVector<int> _rawAxes;
  float _throttleAccumulator = 0.0f;

  bool _enabled = false;
  bool _configuring = false;
  bool _vehicleAvailable = false;
  bool _vehicleSupportsNegativeThrust = false;

  // SDL_Joystick* and SDL_GameController*, kept as void* so this header
  // does not drag SDL in. A device SDL recognises as a gamepad is opened as
  // one, as QGC does, so its axes and buttons come in SDL's standard order
  // whatever the make.
  void* _handle = nullptr;
  void* _gamepad = nullptr;
};

// The calibration wizard: QGC's RemoteControlCalibrationController in
// joystick mode (JoystickConfigController). The user centres the sticks,
// then moves each one to its ends as asked; each step finds the axis that
// moved, waits for it to settle and records which function it is, its
// direction and its endpoint. While sitting centred at the first step,
// every axis's wobble is recorded as its deadband.
class JoystickCalibration : public QObject
{
  Q_OBJECT
public:
  static constexpr int kMinChannelCount = 4;

  explicit JoystickCalibration(Joystick* joystick, QObject* parent = nullptr);
  ~JoystickCalibration() override;

  // Drops any calibration in progress and shows the stored one.
  void start();
  void nextClicked();
  void cancelClicked();
  // Low end of a one-sided control such as a trigger: its rest position.
  void oneSidedClicked();

  bool calibrating() const { return _calibrating; }
  int channelCount() const { return _chanCount; }
  QString statusText() const { return _statusText; }
  QString nextText() const { return _calibrating ? tr("Next") : tr("Calibrate"); }
  bool nextEnabled() const { return _nextEnabled; }
  bool cancelEnabled() const { return _calibrating; }
  bool oneSidedVisible() const;

  int transmitterMode() const { return _transmitterMode; }
  void setTransmitterMode(int mode);

  // Where the diagram's sticks should be: left horizontal, left vertical,
  // right horizontal, right vertical; -1 left/down, 0 centred, 1 right/up.
  std::array<int, 4> stickPositions() const { return _stickPositions; }
  bool singleStickDisplay() const { return _singleStickDisplay; }

  // The value shown for each function: its raw axis, reversed if the axis
  // is, in SDL's -32768..32767.
  bool functionMapped(Joystick::AxisFunction function) const;
  int adjustedValue(Joystick::AxisFunction function) const;
  int deadband(Joystick::AxisFunction function) const;

signals:
  // Anything the status text, buttons or stick diagram show.
  void stateChanged();
  // A new set of axis values arrived.
  void valuesChanged();
  void calibrationCompleted();

private slots:
  void processChannelValues(const QVector<int>& values);

private:
  enum Step
  {
    StepStickNeutral,
    StepThrottleUp,
    StepThrottleDown,
    StepYawRight,
    StepYawLeft,
    StepRollRight,
    StepRollLeft,
    StepPitchUp,
    StepPitchDown,
    StepExtensionHighHorz,
    StepExtensionHighVert,
    StepExtensionLowHorz,
    StepExtensionLowVert,
    StepComplete
  };
  enum InputFn
  {
    InputNone,
    InputCenterWaitBegin,
    InputStickDetect,
    InputStickMin
  };
  enum ButtonFn
  {
    ButtonNone,
    ButtonSaveAllTrims,
    ButtonSaveCalibration
  };
  struct StateEntry
  {
    int function;  // Joystick::AxisFunction, AxisFunctionCount for none
    Step step;
    InputFn input;
    ButtonFn button;
  };
  struct ChannelInfo
  {
    int function = Joystick::AxisFunctionCount;
    bool reversed = false;
    int min = 0;
    int max = 0;
    int trim = 0;
    int deadband = 0;
  };

  void advanceState();
  void setupCurrentState();
  void inputCenterWaitBegin(int channel, int value);
  void inputStickDetect(int function, int channel, int value);
  void inputStickMin(int function, int channel, int value);
  bool stickSettleComplete(int value);
  void saveAllTrims();
  void saveCalibrationValues();
  void applyOneSidedCalibration();
  void startCalibration();
  void stopCalibration();
  void resetInternalCalibrationValues();
  void validateAndAdjustCalibrationValues();
  void readStoredCalibrationValues();
  void saveStoredCalibrationValues();
  bool isOneSidedStep(int step) const;
  static int adjustChannelRawValue(const ChannelInfo& info, int rawValue);

  Joystick* _joystick;
  QVector<StateEntry> _stateMachine;

  // QGC's JoystickConfigController values, for SDL's range.
  static constexpr int _calCenterPoint = 0;
  static constexpr int _calDefaultMinValue = Joystick::AxisMin;
  static constexpr int _calDefaultMaxValue = Joystick::AxisMax;
  // A PS5 controller's centre is noisy, hence this wide.
  static constexpr int _calRoughCenterDelta = 700;
  static constexpr int _calMoveDelta = 32768 / 2;
  static constexpr int _calSettleDelta = 1000;
  static constexpr int _stickDetectSettleMSecs = 300;
  int _calValidMinValue;
  int _calValidMaxValue;

  int _currentStep = -1;
  int _transmitterMode = 2;
  int _chanCount = 0;
  QVector<ChannelInfo> _channelInfo;
  std::array<int, Joystick::AxisFunctionCount> _functionChannel;  // -1 = not mapped
  QVector<int> _channelValueSave;
  QVector<int> _channelRawValue;

  int _stickDetectChannel = -1;
  int _stickDetectValue = 0;
  bool _stickDetectSettleStarted = false;
  QElapsedTimer _stickDetectSettleElapsed;

  bool _calibrating = false;
  bool _nextEnabled = true;
  QString _statusText;
  std::array<int, 4> _stickPositions = { 0, 0, 0, 0 };
  bool _singleStickDisplay = false;
};

// The joystick setup page: QGC's JoystickComponent.qml with its
// RemoteControlCalibration, Buttons, Settings and button monitor parts, as
// a window of its own.
class JoystickConfigWindow : public QWidget
{
  Q_OBJECT
public:
  explicit JoystickConfigWindow(Joystick* joystick, QWidget* parent = nullptr);

  // Calibration is not offered while armed, as in QGC.
  void setVehicleArmed(bool armed);

protected:
  void showEvent(QShowEvent* event) override;
  void hideEvent(QHideEvent* event) override;

private slots:
  void onActiveJoystickChanged();
  void onAvailableJoysticksChanged();
  void onCalibrationStateChanged();
  void onCalibrationValuesChanged();
  void onRawAxes(const QVector<int>& values);
  void onRawButton(int button, bool pressed);
  void onNextClicked();
  void onCalibrationCompleted();
  void refreshEnable();
  void refreshButtonsTab();
  void refreshSettingsTab();
  void storeSettings();

private:
  void buildCalibrationArea(QWidget* parent, QGridLayout* grid);
  QWidget* buildButtonsTab();
  QWidget* buildSettingsTab();
  void rebuildMonitors();

  Joystick* _joystick;
  JoystickCalibration* _calibration;
  bool _armed = false;

  QWidget* _page;
  QLabel* _noJoystickLabel;
  QComboBox* _deviceCombo;
  QCheckBox* _enableCheck;
  QLabel* _calibratedLabel;

  QWidget* _calibrationArea;
  QLabel* _armedLabel;
  JoystickValueBar* _functionBars[Joystick::AxisFunctionCount];
  QLabel* _functionLabels[Joystick::AxisFunctionCount];
  QLabel* _extensionsHeading;
  QLabel* _additionalHeading;
  QComboBox* _modeCombo;
  JoystickStickDisplay* _stickDisplay;
  QPushButton* _cancelButton;
  QPushButton* _oneSidedButton;
  QPushButton* _nextButton;
  QLabel* _statusText;

  QTabWidget* _tabs;
  QGroupBox* _axisMonitorBox;
  QGridLayout* _axisMonitorLayout;
  QVector<JoystickValueBar*> _axisMonitorBars;
  QGroupBox* _buttonMonitorBox;
  QGridLayout* _buttonMonitorLayout;
  QVector<QLabel*> _buttonLamps;

  // Buttons tab
  QComboBox* _buttonIndexCombo;
  QComboBox* _buttonActionCombo;
  QLabel* _assignedButtonsLabel;

  // Settings tab
  QCheckBox* _centerZeroCheck;
  QCheckBox* _smoothingCheck;
  QSlider* _expoSlider;
  QLabel* _expoValueLabel;
  QCheckBox* _negativeThrustCheck;
  QCheckBox* _advancedCheck;
  QGroupBox* _advancedBox;
  QCheckBox* _circleCorrectionCheck;
  QDoubleSpinBox* _axisFrequencySpin;
  QCheckBox* _deadbandCheck;
  QCheckBox* _pitchExtensionCheck;
  QCheckBox* _rollExtensionCheck;
  QRadioButton* _auxManualControlRadio;
  QRadioButton* _auxRcOverrideRadio;
  QCheckBox* _auxChecks[Joystick::AdditionalAxisCount];
};
