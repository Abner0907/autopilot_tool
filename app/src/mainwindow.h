#pragma once

#include <QElapsedTimer>
#include <QList>
#include <QMainWindow>
#include <memory>

#include "app_theme.h"
#include "mavlink_link.h"
#include "mavlink_forwarder.h"
#include "mavlink_receiver.h"
#include "status_panel.h"
#include "param_panel.h"
#include "motor_test_panel.h"
#include "attitude_indicator.h"
#include "status_text_panel.h"
#include "console_panel.h"
#include "mavlink_inspector.h"
#include "inspector_window.h"
#include "parameter_viewer_window.h"
#include "vehicle_param_metadata.h"
#include "log_download_window.h"
#include "ulog_viewer_window.h"
#include "firmware_upgrade_window.h"
#include "esc_file_transfer_panel.h"
#include "vehicle_ui_window.h"

class QCheckBox;
class QFrame;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
class QTimer;

class MainWindow : public QMainWindow
{
  Q_OBJECT
public:
  explicit MainWindow(std::unique_ptr<MavlinkLink> link, QWidget* parent = nullptr);

private slots:
  void onFirmwareVersionReceived(const QString& version);
  void onUuidVersionReceived(const QString& uuid);
  void onParamValueReceived(const QString& paramId, double value, quint8 paramType);
  void onLinkErrorOccurred(const QString& message);
  void onConnectClicked();
  void onDisconnectClicked();
  void onOpenInspectorClicked();
  void onOpenParameterViewerClicked();
  void onOpenLogDownloadClicked();
  void onOpenULogViewerClicked();
  void onOpenFirmwareUpgradeClicked();
  void onAttitudeIndicatorClicked();
  void onForwardingToggled(bool enabled);
  void onForwardingError(const QString& message);
  void updateForwardingStats();

private:
  void onCalibrationClicked();
  void setLink(std::unique_ptr<MavlinkLink> link);
  void setConnectButtonsForLink(bool connected);
  // Everything the vehicle sends and everything we send it is copied to
  // the forwarder, so a mirror carries the whole conversation. Called for
  // each new link, since the link object is what changes.
  void connectForwarding(MavlinkLink* link);
  QWidget* buildSidebar(QWidget* parent);
  QWidget* buildTopHeader(QWidget* parent);
  QWidget* buildTopVehicleBar(QWidget* parent, bool stackVertically);
  QWidget* buildForwardingRow(QWidget* parent);
  void setSidebarCollapsed(bool collapsed);
  void applyThemePreset(AppTheme::BackgroundPreset preset, bool persist = true);
  void updateThemeSwatchStyles();
  void updateConnectionChrome(bool connected, const QString& statusText, const QString& colorHint = QString());
  void updateSidebarPreflightCard();

  std::unique_ptr<MavlinkLink> _link;
  MavlinkReceiver* _receiver;
  StatusPanel* _statusPanel;
  ParamPanel* _paramPanel;
  MotorTestPanel* _motorTestPanel;
  AttitudeIndicator* _attitudeIndicator;
  QLabel* _firmwareVersionLabel;
  QLabel* _uuidVersionLabel;  // AUTOPILOT_VERSION os_custom_version + uid2, as text
  QLabel* _vehicleModeLabel;  // "Vehicle" or "Simulation", from SYS_HITL
  QLabel* _linkStatusLabel;   // reflects SerialLink's auto-reconnect state
  QLabel* _headerConnPill = nullptr;
  // Exactly one of these is enabled at a time: Connect while there is no
  // link, Disconnect while there is one. See setLink() and
  // onLinkErrorOccurred().
  QPushButton* _connectButton;
  QPushButton* _disconnectButton;

  // Persistent Figma BenchSidebar controls.
  QWidget* _centralRoot = nullptr;
  AppTheme::BackgroundPreset _themePreset = AppTheme::BackgroundPreset::MintSage;
  QList<QPushButton*> _themeSwatchButtons;
  QFrame* _sidebarFrame = nullptr;
  QWidget* _sidebarBrandText = nullptr;
  QLabel* _sidebarGroupLabel = nullptr;
  QPushButton* _sidebarToggleBtn = nullptr;
  QFrame* _sidebarStatusCard = nullptr;
  QLabel* _sidebarStatusTitle = nullptr;
  QLabel* _sidebarStatusDetail = nullptr;
  QLabel* _sidebarVersionLabel = nullptr;
  QList<QPushButton*> _sidebarNavButtons;
  QList<QString> _sidebarNavLabels;
  bool _sidebarCollapsed = false;
  bool _linkConnected = false;
  int _criticalPreflightCount = 0;

  // Outbound UDP mirror of the link's traffic - see mavlink_forwarder.h.
  MavlinkForwarder* _forwarder = nullptr;
  QCheckBox* _forwardEnableCheck = nullptr;
  QLabel* _forwardBadge = nullptr;
  QLineEdit* _forwardAddressEdit = nullptr;
  QSpinBox* _forwardPortSpin = nullptr;
  QLabel* _forwardStatusLabel = nullptr;
  // The counters move on every datagram; polling them once a second keeps
  // the label off the telemetry hot path.
  QTimer* _forwardStatsTimer = nullptr;
  StatusTextPanel* _statusTextPanel;
  ConsolePanel* _consolePanel;
  EscFileTransferPanel* _escFileTransferPanel;
  MavlinkInspector* _inspector;
  InspectorWindow* _inspectorWindow = nullptr;
  ParameterViewerWindow* _parameterViewerWindow = nullptr;
  // The vehicle's own parameter metadata, downloaded once per vehicle and
  // shared by everything that describes a parameter.
  VehicleParamMetadata* _vehicleParamMetadata = nullptr;
  LogDownloadWindow* _logDownloadWindow = nullptr;
  ULogViewerWindow* _ulogViewerWindow = nullptr;
  FirmwareUpgradeWindow* _firmwareUpgradeWindow = nullptr;

  // Hidden until unlocked by ten consecutive clicks on the attitude
  // indicator - see onAttitudeIndicatorClicked(). It can arm and fly a
  // vehicle, which is why it is not on the toolbar; the Advanced window
  // opens from inside it.
  VehicleUiWindow* _vehicleUiWindow = nullptr;
  int _attitudeClickCount = 0;
  QElapsedTimer _lastAttitudeClick;
};
