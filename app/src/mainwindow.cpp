#include "calibration_feature.h"
#if ATHENA_ENABLE_VIO_CALIBRATION
#include "calibration/launcher.h"
#endif
#include "mainwindow.h"

#include "app_theme.h"
#include "athena_version.h"
#include "connect_dialog.h"
#include "screen_scaling.h"

#include <QCheckBox>
#include <QFontDatabase>
#include <QFrame>
#include <QHBoxLayout>
#include <QIcon>
#include <QLabel>
#include <QLineEdit>
#include <QPixmap>
#include <QPushButton>
#include <QRegularExpression>
#include <QRegularExpressionValidator>
#include <QScrollArea>
#include <QSettings>
#include <QSpinBox>
#include <QSplitter>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

namespace
{
// The forwarding target is remembered between runs: it is a fixed machine
// on a fixed subnet, and retyping an address every launch is the kind of
// friction that makes a feature go unused.
constexpr char kForwardAddressKey[] = "forwarding/address";
constexpr char kForwardPortKey[] = "forwarding/port";
constexpr char kForwardEnabledKey[] = "forwarding/enabled";
constexpr char kThemePresetKey[] = "ui/themePreset";

QSettings appSettings()
{
  // Same organization/application pair the ULog viewer already uses, so
  // everything lands in one settings file.
  return QSettings("Athena", "Athena");
}

QString forwardStatusStyle(const QString& color = QString())
{
  const QString effective = color.isEmpty() ? QStringLiteral("#6b7280") : color;
  return QStringLiteral("font-size: 11px; font-weight: 600; color: %1;").arg(effective);
}

QString forwardBadgeStyle(bool active)
{
  if (active)
  {
    return QStringLiteral(
        "background: #eafbf3; color: #12a165; border-radius: 8px; padding: 2px 8px; "
        "font-size: 10px; font-weight: 700;");
  }
  return QStringLiteral(
      "background: #f3f4f6; color: #6b7280; border-radius: 8px; padding: 2px 8px; "
      "font-size: 10px; font-weight: 700;");
}

QLabel* makeMonoBadge(const QString& text, QWidget* parent)
{
  auto* badge = new QLabel(text, parent);
  badge->setObjectName("monoBadge");
  QFont f = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  f.setPointSize(9);
  f.setWeight(QFont::DemiBold);
  badge->setFont(f);
  return badge;
}
}  // namespace

MainWindow::MainWindow(std::unique_ptr<MavlinkLink> link, QWidget* parent)
  : QMainWindow(parent)
{
  // ATHENA_VERSION is the git tag, from the CMake-generated
  // version.h. QLatin1String, not the bare pointer: arg() must pick the
  // QString overload for a value that is only ever ASCII.
  setWindowTitle(QString("Athena (%1)").arg(QLatin1String(ATHENA_VERSION)));

  _receiver = new MavlinkReceiver(this);
  connect(_receiver, &MavlinkReceiver::firmwareVersionReceived, this, &MainWindow::onFirmwareVersionReceived);
  connect(_receiver, &MavlinkReceiver::uuidVersionReceived, this, &MainWindow::onUuidVersionReceived);
  connect(_receiver, &MavlinkReceiver::paramValueReceived, this, &MainWindow::onParamValueReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, [this]() { _receiver->requestParam("SYS_HITL"); });

  _inspector = new MavlinkInspector(this);
  connect(_receiver, &MavlinkReceiver::messageReceived, _inspector, &MavlinkInspector::onMessageReceived);

  _forwarder = new MavlinkForwarder(this);
  connect(_forwarder, &MavlinkForwarder::errorOccurred, this, &MainWindow::onForwardingError);
  // The half of the conversation we generate. The vehicle's half is hooked
  // up per link, in connectForwarding().
  connect(_receiver, &MavlinkReceiver::bytesToSend, _forwarder, &MavlinkForwarder::forward);

  // Fetched from the vehicle as soon as one is seen, so the parameter
  // panel below and the Parameter Viewer both describe parameters the way
  // the firmware that is running does - see VehicleParamMetadata.
  _vehicleParamMetadata = new VehicleParamMetadata(_receiver, this);

  auto* central = new QWidget(this);
  _centralRoot = central;
  _themePreset = AppTheme::presetFromId(appSettings().value(kThemePresetKey, "mint_sage").toString());
  AppTheme::apply(central, _themePreset);

  const bool stackVertically = ScreenScaling::preferVerticalStacking();
  const QBoxLayout::Direction rowDirection =
      stackVertically ? QBoxLayout::TopToBottom : QBoxLayout::LeftToRight;

  // Root shell: persistent Figma BenchSidebar on the left + light #f9f9f9
  // workspace on the right.
  auto* rootLayout = new QHBoxLayout(central);
  rootLayout->setContentsMargins(0, 0, 0, 0);
  rootLayout->setSpacing(0);

  if (!stackVertically)
  {
    rootLayout->addWidget(buildSidebar(central));
  }

  auto* rightPane = new QWidget(central);
  auto* rightLayout = new QVBoxLayout(rightPane);
  rightLayout->setContentsMargins(0, 0, 0, 0);
  rightLayout->setSpacing(0);

  rightLayout->addWidget(buildTopHeader(rightPane));

  // Main 3-zone workspace container.
  auto* workspace = new QWidget(rightPane);
  auto* workspaceLayout = new QVBoxLayout(workspace);
  workspaceLayout->setContentsMargins(12, 11, 12, 10);
  workspaceLayout->setSpacing(6);

  // --- Zone 1: TopVehicleBar (Vehicle info + forwarding | Attitude dial) ---
  workspaceLayout->addWidget(buildTopVehicleBar(workspace, stackVertically));

  // --- Zone 2: Middle 7:5 grid (Sensors + Params | File Transfer + Motor) ---
  auto* middleRow = new QBoxLayout(rowDirection);
  middleRow->setContentsMargins(0, 0, 0, 0);
  middleRow->setSpacing(6);

  auto* leftColumn = new QVBoxLayout;
  leftColumn->setContentsMargins(0, 0, 0, 0);
  leftColumn->setSpacing(6);

  _statusPanel = new StatusPanel(_receiver, workspace);
  leftColumn->addWidget(AppTheme::makeCard("Raw sensors & GPS", _statusPanel, workspace));

  _paramPanel = new ParamPanel(_receiver, _vehicleParamMetadata, workspace);
  leftColumn->addWidget(AppTheme::makeCard("Quick Parameter Control", _paramPanel, workspace, nullptr,
                                           makeMonoBadge("MAVLink PARAM", workspace)));

  middleRow->addLayout(leftColumn, /*stretch=*/7);

  auto* rightColumn = new QVBoxLayout;
  rightColumn->setContentsMargins(0, 0, 0, 0);
  rightColumn->setSpacing(6);

  _escFileTransferPanel = new EscFileTransferPanel(_receiver, workspace);
  rightColumn->addWidget(AppTheme::makeCard("MicroSD File Transfer", _escFileTransferPanel, workspace, nullptr,
                                            makeMonoBadge("MAVLink FTP", workspace)));

  _motorTestPanel = new MotorTestPanel(_receiver, workspace);
  rightColumn->addWidget(AppTheme::makeCard("Motor & ESC Spin Bench", _motorTestPanel, workspace, nullptr,
                                            _motorTestPanel->statusBadge()));

  middleRow->addLayout(rightColumn, /*stretch=*/5);
  workspaceLayout->addLayout(middleRow);

  // --- Zone 3: Bottom 6:6 splitter (MAVLink Shell Console | Preflight Log) ---
  auto* bottomSplitter = new QSplitter(stackVertically ? Qt::Vertical : Qt::Horizontal, workspace);
  bottomSplitter->setChildrenCollapsible(false);
  bottomSplitter->setHandleWidth(6);

  _consolePanel = new ConsolePanel(_receiver, bottomSplitter);
  auto* nshLabel = new QLabel("nsh>", bottomSplitter);
  nshLabel->setObjectName("dimLabel");
  QFont mono = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  mono.setPointSize(9);
  nshLabel->setFont(mono);
  bottomSplitter->addWidget(AppTheme::makeCard("MAVLink Shell Console", _consolePanel, bottomSplitter,
                                               makeMonoBadge("SERIAL_CONTROL", bottomSplitter), nshLabel));

  _statusTextPanel = new StatusTextPanel(_receiver, bottomSplitter);
  connect(_statusTextPanel, &StatusTextPanel::criticalCountChanged, this, [this](int count) {
    _criticalPreflightCount = count;
    updateSidebarPreflightCard();
  });
  bottomSplitter->addWidget(AppTheme::makeCard("Preflight & Diagnostic Log", _statusTextPanel, bottomSplitter,
                                               _statusTextPanel->statusBadge(), _statusTextPanel->headerControls()));

  bottomSplitter->setStretchFactor(0, 1);
  bottomSplitter->setStretchFactor(1, 1);
  workspaceLayout->addWidget(bottomSplitter, /*stretch=*/1);

  rightLayout->addWidget(workspace, /*stretch=*/1);
  rootLayout->addWidget(rightPane, /*stretch=*/1);

  // A QScrollArea decouples "window's minimum size" from "content's natural
  // size": main.cpp unwraps this scroll area via
  // ScreenScaling::fitContentToWindow(), and any direct caller gets clean
  // scrolling if the viewport is smaller than the content.
  auto* scrollArea = new QScrollArea(this);
  scrollArea->setFrameShape(QFrame::NoFrame);
  scrollArea->setWidget(central);
  scrollArea->setWidgetResizable(true);
  setCentralWidget(scrollArea);

  setLink(std::move(link));
  updateSidebarPreflightCard();
}

QWidget* MainWindow::buildSidebar(QWidget* parent)
{
  _sidebarFrame = new QFrame(parent);
  _sidebarFrame->setObjectName("benchSidebar");
  _sidebarFrame->setFixedWidth(218);

  auto* layout = new QVBoxLayout(_sidebarFrame);
  layout->setContentsMargins(12, 14, 12, 14);
  layout->setSpacing(6);

  // Brand row: Athena icon + title/subtitle + collapse toggle.
  auto* brandRow = new QHBoxLayout;
  brandRow->setContentsMargins(2, 0, 0, 4);
  brandRow->setSpacing(10);

  auto* logoLabel = new QLabel(_sidebarFrame);
  const QPixmap logoPix(":/icon_auto.png");
  if (!logoPix.isNull())
  {
    logoLabel->setPixmap(logoPix.scaled(32, 32, Qt::KeepAspectRatio, Qt::SmoothTransformation));
  }
  logoLabel->setFixedSize(32, 32);
  brandRow->addWidget(logoLabel);

  _sidebarBrandText = new QWidget(_sidebarFrame);
  auto* brandTextLayout = new QVBoxLayout(_sidebarBrandText);
  brandTextLayout->setContentsMargins(0, 0, 0, 0);
  brandTextLayout->setSpacing(0);
  auto* brandTitle = new QLabel("Athena", _sidebarBrandText);
  brandTitle->setObjectName("sidebarBrand");
  auto* brandSub = new QLabel("Outbound Bench UI", _sidebarBrandText);
  brandSub->setObjectName("sidebarSub");
  brandTextLayout->addWidget(brandTitle);
  brandTextLayout->addWidget(brandSub);
  brandRow->addWidget(_sidebarBrandText, /*stretch=*/1);

  _sidebarToggleBtn = new QPushButton(_sidebarFrame);
  _sidebarToggleBtn->setObjectName("sidebarToggle");
  _sidebarToggleBtn->setFixedSize(26, 26);
  _sidebarToggleBtn->setIcon(QIcon(":/icons/chevron_left.png"));
  _sidebarToggleBtn->setIconSize(QSize(12, 12));
  _sidebarToggleBtn->setCursor(Qt::PointingHandCursor);
  _sidebarToggleBtn->setToolTip("Collapse sidebar");
  connect(_sidebarToggleBtn, &QPushButton::clicked, this, [this]() { setSidebarCollapsed(!_sidebarCollapsed); });
  brandRow->addWidget(_sidebarToggleBtn);

  layout->addLayout(brandRow);

  auto* topDivider = new QFrame(_sidebarFrame);
  topDivider->setObjectName("hairline");
  topDivider->setFixedHeight(1);
  layout->addWidget(topDivider);
  layout->addSpacing(6);

  _sidebarGroupLabel = new QLabel("VEHICLE DIAGNOSTICS", _sidebarFrame);
  _sidebarGroupLabel->setObjectName("sidebarGroup");
  layout->addWidget(_sidebarGroupLabel);
  layout->addSpacing(2);

  struct NavEntry
  {
    const char* label;
    const char* icon;
    bool isActive;
    void (MainWindow::*slot)();
  };
  static const NavEntry kNavItems[] = {
    { "Vehicle Inspector", ":/icons/nav_console_active.png", true, nullptr },
    { "MAVLink Inspector", ":/icons/nav_mavlink.png", false, &MainWindow::onOpenInspectorClicked },
    { "Parameter Viewer", ":/icons/nav_params.png", false, &MainWindow::onOpenParameterViewerClicked },
    { "Log Download", ":/icons/nav_logs.png", false, &MainWindow::onOpenLogDownloadClicked },
    { "Log Viewer", ":/icons/nav_ulog.png", false, &MainWindow::onOpenULogViewerClicked },
#if ATHENA_ENABLE_VIO_CALIBRATION
    { "VIO Calibration", ":/icons/nav_ulog.png", false, &MainWindow::onCalibrationClicked },
#endif
    { "Firmware Upgrade", ":/icons/nav_firmware.png", false, &MainWindow::onOpenFirmwareUpgradeClicked },
  };

  _sidebarNavButtons.clear();
  _sidebarNavLabels.clear();

  for (const NavEntry& item : kNavItems)
  {
    auto* btn = new QPushButton(item.label, _sidebarFrame);
    btn->setObjectName("navItem");
    btn->setIcon(QIcon(item.icon));
    btn->setIconSize(QSize(16, 16));
    btn->setCursor(Qt::PointingHandCursor);
    btn->setToolTip(item.label);
    if (item.isActive)
    {
      btn->setProperty("active", true);
    }
    if (item.slot)
    {
      connect(btn, &QPushButton::clicked, this, item.slot);
    }
    else
    {
      connect(btn, &QPushButton::clicked, this, [this]() {
        raise();
        activateWindow();
      });
    }
#if ATHENA_ENABLE_VIO_CALIBRATION
    if (item.slot == &MainWindow::onCalibrationClicked)
    {
      auto& launcher = calibration::Launcher::instance();
      btn->setVisible(launcher.isUnlocked());
      connect(&launcher, &calibration::Launcher::unlocked, btn, &QWidget::show);
    }
#endif
    layout->addWidget(btn);
    _sidebarNavButtons.append(btn);
    _sidebarNavLabels.append(QString::fromLatin1(item.label));
  }

  layout->addStretch(1);

  // Bottom preflight / bench readiness card.
  _sidebarStatusCard = new QFrame(_sidebarFrame);
  _sidebarStatusCard->setObjectName("sidebarStatusCard");
  auto* statusCardLayout = new QVBoxLayout(_sidebarStatusCard);
  statusCardLayout->setContentsMargins(12, 10, 12, 10);
  statusCardLayout->setSpacing(3);

  _sidebarStatusTitle = new QLabel("Waiting for Link", _sidebarStatusCard);
  _sidebarStatusTitle->setStyleSheet("font-size: 12px; font-weight: 700; color: #151e23;");
  statusCardLayout->addWidget(_sidebarStatusTitle);

  _sidebarStatusDetail = new QLabel("Connect a vehicle to begin inspection.", _sidebarStatusCard);
  _sidebarStatusDetail->setWordWrap(true);
  _sidebarStatusDetail->setStyleSheet("font-size: 11px; color: #6b7280;");
  statusCardLayout->addWidget(_sidebarStatusDetail);

  layout->addWidget(_sidebarStatusCard);
  layout->addSpacing(4);

  _sidebarVersionLabel = new QLabel(QString("Athena · %1").arg(QLatin1String(ATHENA_VERSION)), _sidebarFrame);
  _sidebarVersionLabel->setObjectName("dimLabel");
  _sidebarVersionLabel->setAlignment(Qt::AlignCenter);
  layout->addWidget(_sidebarVersionLabel);

  return _sidebarFrame;
}

void MainWindow::setSidebarCollapsed(bool collapsed)
{
  _sidebarCollapsed = collapsed;
  if (!_sidebarFrame)
  {
    return;
  }

  _sidebarFrame->setFixedWidth(collapsed ? 64 : 218);
  if (_sidebarBrandText)
  {
    _sidebarBrandText->setVisible(!collapsed);
  }
  if (_sidebarGroupLabel)
  {
    _sidebarGroupLabel->setVisible(!collapsed);
  }
  if (_sidebarStatusCard)
  {
    _sidebarStatusCard->setVisible(!collapsed);
  }
  if (_sidebarVersionLabel)
  {
    _sidebarVersionLabel->setVisible(!collapsed);
  }
  if (_sidebarToggleBtn)
  {
    _sidebarToggleBtn->setIcon(QIcon(collapsed ? ":/icons/chevron_right.png" : ":/icons/chevron_left.png"));
    _sidebarToggleBtn->setToolTip(collapsed ? "Expand sidebar" : "Collapse sidebar");
  }

  for (int i = 0; i < _sidebarNavButtons.size(); ++i)
  {
    QPushButton* btn = _sidebarNavButtons[i];
    btn->setText(collapsed ? QString() : _sidebarNavLabels[i]);
    btn->setStyleSheet(collapsed ? QStringLiteral("padding: 9px 0px; text-align: center;") : QString());
  }
}

QWidget* MainWindow::buildTopHeader(QWidget* parent)
{
  auto* header = new QFrame(parent);
  header->setObjectName("topHeader");
  auto* layout = new QHBoxLayout(header);
  layout->setContentsMargins(18, 10, 18, 10);
  layout->setSpacing(10);

  auto* title = new QLabel("Vehicle Inspector", header);
  title->setObjectName("pageTitle");
  layout->addWidget(title);

  layout->addStretch(1);

  // Popular background color preset switcher (persisted in QSettings).
  auto* themeBar = new QFrame(header);
  themeBar->setObjectName("themeSwitcher");
  auto* themeLayout = new QHBoxLayout(themeBar);
  themeLayout->setContentsMargins(10, 4, 10, 4);
  themeLayout->setSpacing(6);

  auto* themeCaption = new QLabel("Theme", themeBar);
  themeCaption->setObjectName("dimLabel");
  themeLayout->addWidget(themeCaption);

  _themeSwatchButtons.clear();
  for (const AppTheme::PresetInfo& info : AppTheme::presets())
  {
    auto* swatch = new QPushButton(themeBar);
    swatch->setFixedSize(16, 16);
    swatch->setCursor(Qt::PointingHandCursor);
    swatch->setToolTip(QString::fromUtf8(info.label));
    const AppTheme::BackgroundPreset preset = info.preset;
    connect(swatch, &QPushButton::clicked, this, [this, preset]() { applyThemePreset(preset); });
    themeLayout->addWidget(swatch);
    _themeSwatchButtons.append(swatch);
  }
  updateThemeSwatchStyles();
  layout->addWidget(themeBar);

  _headerConnPill = new QLabel("Offline", header);
  _headerConnPill->setStyleSheet(AppTheme::connectionPillStyle(false));
  layout->addWidget(_headerConnPill);

  auto* versionChip = new QLabel(QLatin1String(ATHENA_VERSION), header);
  versionChip->setObjectName("subtleBadge");
#if ATHENA_ENABLE_VIO_CALIBRATION
  auto& launcher = calibration::Launcher::instance();
  launcher.watchVersion(versionChip, this);
  if (!_sidebarFrame)
  {
    auto* shortcut = new QPushButton("VIO Calibration", header);
    shortcut->setVisible(launcher.isUnlocked());
    connect(&launcher, &calibration::Launcher::unlocked, shortcut, &QWidget::show);
    connect(shortcut, &QPushButton::clicked, this, &MainWindow::onCalibrationClicked);
    layout->addWidget(shortcut);
  }
#endif
  layout->addWidget(versionChip);

  return header;
}

void MainWindow::applyThemePreset(AppTheme::BackgroundPreset preset, bool persist)
{
  _themePreset = preset;
  if (persist)
  {
    appSettings().setValue(kThemePresetKey, AppTheme::presetId(preset));
  }
  if (_centralRoot)
  {
    AppTheme::apply(_centralRoot, preset);
    for (QFrame* card : _centralRoot->findChildren<QFrame*>("card"))
    {
      card->update();
    }
  }
  updateSidebarPreflightCard();
  updateThemeSwatchStyles();
}

void MainWindow::updateThemeSwatchStyles()
{
  const auto& list = AppTheme::presets();
  for (int i = 0; i < _themeSwatchButtons.size() && i < list.size(); ++i)
  {
    const AppTheme::PresetInfo& info = list[i];
    const bool selected = (info.preset == _themePreset);
    _themeSwatchButtons[i]->setStyleSheet(
        QStringLiteral("QPushButton { background: %1; border: %2px solid %3; border-radius: 8px; padding: 0px; }"
                       "QPushButton:hover { border: 2px solid #1b59f8; }")
            .arg(QLatin1String(info.swatchHex))
            .arg(selected ? 2 : 1)
            .arg(selected ? QStringLiteral("#1b59f8") : QStringLiteral("#9ca3af")));
  }
}

QWidget* MainWindow::buildTopVehicleBar(QWidget* parent, bool stackVertically)
{
  auto* container = new QWidget(parent);
  auto* row = new QBoxLayout(stackVertically ? QBoxLayout::TopToBottom : QBoxLayout::LeftToRight, container);
  row->setContentsMargins(0, 0, 0, 0);
  row->setSpacing(6);

  // Left card: vehicle identity, connect/disconnect actions, UUID + link
  // status, and UDP forwarding bar.
  auto* infoCard = AppTheme::createCardFrame(container);
  auto* infoLayout = new QVBoxLayout(infoCard);
  infoLayout->setContentsMargins(20, 15, 20, 19);
  infoLayout->setSpacing(9);

  // Row 1: Firmware Version | Mode + Connect / Disconnect buttons.
  auto* topStrip = new QHBoxLayout;
  topStrip->setContentsMargins(0, 0, 0, 0);
  topStrip->setSpacing(8);

  auto* fwCaption = new QLabel("Firmware Version", infoCard);
  fwCaption->setObjectName("metricCaption");
  topStrip->addWidget(fwCaption);

  _firmwareVersionLabel = new QLabel("--", infoCard);
  _firmwareVersionLabel->setObjectName("metricValueBlue");
  topStrip->addWidget(_firmwareVersionLabel);

  auto* sep = new QFrame(infoCard);
  sep->setObjectName("hairline");
  sep->setFixedWidth(1);
  sep->setFixedHeight(16);
  topStrip->addWidget(sep);

  auto* modeCaption = new QLabel("Mode", infoCard);
  modeCaption->setObjectName("metricCaption");
  topStrip->addWidget(modeCaption);

  _vehicleModeLabel = new QLabel("--", infoCard);
  _vehicleModeLabel->setObjectName("metricValueBlue");
  topStrip->addWidget(_vehicleModeLabel);

  topStrip->addStretch(1);

  _connectButton = new QPushButton("Connect...", infoCard);
  _connectButton->setObjectName("primary");
  _connectButton->setMinimumWidth(96);
  _connectButton->setCursor(Qt::PointingHandCursor);
  connect(_connectButton, &QPushButton::clicked, this, &MainWindow::onConnectClicked);
  topStrip->addWidget(_connectButton);

  // Releases the serial port / UDP or TCP socket so another application can
  // take it over - closing the link is not enough on its own, since a
  // SerialLink or TcpLink left in place would keep retrying the open from
  // its reconnect timer and grab the device back.
  _disconnectButton = new QPushButton("Disconnect", infoCard);
  _disconnectButton->setObjectName("dangerOutline");
  _disconnectButton->setMinimumWidth(96);
  _disconnectButton->setCursor(Qt::PointingHandCursor);
  _disconnectButton->setToolTip("Close the link and release the port for other applications");
  connect(_disconnectButton, &QPushButton::clicked, this, &MainWindow::onDisconnectClicked);
  topStrip->addWidget(_disconnectButton);

  infoLayout->addLayout(topStrip);

  // Row 2: Recessed sub-card with selectable UUID Version + Link status pill.
  auto* uuidCard = new QFrame(infoCard);
  uuidCard->setObjectName("subCard");
  auto* uuidRow = new QHBoxLayout(uuidCard);
  uuidRow->setContentsMargins(10, 6, 10, 6);
  uuidRow->setSpacing(8);

  auto* uuidCaption = new QLabel("UUID Version", uuidCard);
  uuidCaption->setObjectName("metricCaption");
  uuidRow->addWidget(uuidCaption);

  // Selectable, because an identity string exists to be copied into a
  // report.
  _uuidVersionLabel = new QLabel("--", uuidCard);
  _uuidVersionLabel->setObjectName("uuidValue");
  QFont uuidFont = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  uuidFont.setPointSize(10);
  uuidFont.setWeight(QFont::Bold);
  _uuidVersionLabel->setFont(uuidFont);
  _uuidVersionLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
  uuidRow->addWidget(_uuidVersionLabel);

  uuidRow->addStretch(1);

  _linkStatusLabel = new QLabel(uuidCard);
  _linkStatusLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  _linkStatusLabel->setWordWrap(false);
  uuidRow->addWidget(_linkStatusLabel);

  infoLayout->addWidget(uuidCard);

  // Row 3: Outbound UDP mirror controls.
  infoLayout->addWidget(buildForwardingRow(infoCard));

  row->addWidget(infoCard, /*stretch=*/9);

  // Right card: Attitude dial + telemetry readout (10-click unlock preserved).
  auto* attCard = AppTheme::createCardFrame(container);
  auto* attLayout = new QVBoxLayout(attCard);
  attLayout->setContentsMargins(18, 13, 18, 17);
  attLayout->setSpacing(0);

  _attitudeIndicator = new AttitudeIndicator(_receiver, attCard);
  connect(_attitudeIndicator, &AttitudeIndicator::clicked, this, &MainWindow::onAttitudeIndicatorClicked);
  attLayout->addWidget(_attitudeIndicator, 0, Qt::AlignCenter);

  row->addWidget(attCard, /*stretch=*/3);
  return container;
}

// "[x] Forward to [UDP OFF] [192.168.1.255] : [14550]  <status>" on one line.
QWidget* MainWindow::buildForwardingRow(QWidget* parent)
{
  auto* row = new QWidget(parent);
  auto* layout = new QHBoxLayout(row);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(6);

  _forwardEnableCheck = new QCheckBox("Forward to", row);
  _forwardEnableCheck->setToolTip(
      "Send a copy of this link's MAVLink traffic to another machine over UDP.\n"
      "One-way: nothing coming back on that socket is sent to the vehicle.\n"
      "A broadcast address (e.g. 192.168.1.255) reaches every machine on that subnet.");
  layout->addWidget(_forwardEnableCheck);

  _forwardBadge = new QLabel("UDP OFF", row);
  _forwardBadge->setStyleSheet(forwardBadgeStyle(false));
  layout->addWidget(_forwardBadge);

  auto settings = appSettings();

  _forwardAddressEdit = new QLineEdit(settings.value(kForwardAddressKey, "192.168.1.255").toString(), row);
  _forwardAddressEdit->setMinimumWidth(124);
  _forwardAddressEdit->setMaximumWidth(160);
  // A literal address only - MavlinkForwarder does not resolve hostnames.
  // The validator is deliberately loose (it has to accept a half-typed
  // address); setTarget() is what actually decides if it parses.
  _forwardAddressEdit->setValidator(
      new QRegularExpressionValidator(QRegularExpression("[0-9a-fA-F.:]{0,45}"), _forwardAddressEdit));
  _forwardAddressEdit->setPlaceholderText("192.168.1.6");
  layout->addWidget(_forwardAddressEdit);

  auto* colon = new QLabel(":", row);
  colon->setObjectName("dimLabel");
  layout->addWidget(colon);

  _forwardPortSpin = new QSpinBox(row);
  _forwardPortSpin->setRange(1, 65535);
  _forwardPortSpin->setFixedWidth(78);
  _forwardPortSpin->setValue(settings.value(kForwardPortKey, 14550).toInt());
  layout->addWidget(_forwardPortSpin);

  _forwardStatusLabel = new QLabel(row);
  _forwardStatusLabel->setStyleSheet(forwardStatusStyle());
  layout->addWidget(_forwardStatusLabel);
  layout->addStretch(1);

  // Changing where the copy goes while it is running retargets it, rather
  // than silently continuing to send to the old address until the checkbox
  // is toggled.
  const auto retarget = [this]() {
    if (_forwardEnableCheck->isChecked())
    {
      onForwardingToggled(true);
    }
  };
  connect(_forwardAddressEdit, &QLineEdit::editingFinished, this, retarget);
  connect(_forwardPortSpin, QOverload<int>::of(&QSpinBox::valueChanged), this, retarget);
  connect(_forwardEnableCheck, &QCheckBox::toggled, this, &MainWindow::onForwardingToggled);

  _forwardStatsTimer = new QTimer(this);
  _forwardStatsTimer->setInterval(1000);
  connect(_forwardStatsTimer, &QTimer::timeout, this, &MainWindow::updateForwardingStats);

  // Restored last, so toggling it runs the normal enable path (validate,
  // open the socket, start the stats timer) instead of duplicating it.
  _forwardEnableCheck->setChecked(settings.value(kForwardEnabledKey, false).toBool());
  return row;
}

void MainWindow::onForwardingToggled(bool enabled)
{
  auto settings = appSettings();
  settings.setValue(kForwardEnabledKey, enabled);

  if (!enabled)
  {
    _forwarder->setEnabled(false);
    _forwardStatsTimer->stop();
    if (_forwardBadge)
    {
      _forwardBadge->setText("UDP OFF");
      _forwardBadge->setStyleSheet(forwardBadgeStyle(false));
    }
    _forwardStatusLabel->setStyleSheet(forwardStatusStyle());
    _forwardStatusLabel->clear();
    return;
  }

  const QString address = _forwardAddressEdit->text().trimmed();
  const quint16 port = static_cast<quint16>(_forwardPortSpin->value());
  if (!_forwarder->setTarget(address, port))
  {
    // Unchecking re-enters this function with `enabled` false, which
    // clears the message - so the text is set afterwards, not before.
    _forwardEnableCheck->setChecked(false);
    _forwardStatusLabel->setStyleSheet(forwardStatusStyle("#e51837"));
    _forwardStatusLabel->setText(QString("Not an IP address: %1").arg(address));
    return;
  }

  settings.setValue(kForwardAddressKey, address);
  settings.setValue(kForwardPortKey, port);

  // setEnabled(true) on an already-enabled forwarder is a no-op, and a
  // retarget has to actually take effect - so cycle it.
  _forwarder->setEnabled(false);
  _forwarder->setEnabled(true);
  _forwardStatsTimer->start();
  if (_forwardBadge)
  {
    _forwardBadge->setText("UDP ON");
    _forwardBadge->setStyleSheet(forwardBadgeStyle(true));
  }
  _forwardStatusLabel->setStyleSheet(forwardStatusStyle("#12a165"));
  _forwardStatusLabel->setText(QString("-> %1").arg(_forwarder->targetDescription()));
}

void MainWindow::updateForwardingStats()
{
  if (!_forwarder->isEnabled())
  {
    return;
  }
  const quint64 packets = _forwarder->packetsForwarded();
  // 0 packets after a second of being on is the interesting case: it means
  // the link is idle or not connected, not that forwarding is broken.
  _forwardStatusLabel->setStyleSheet(forwardStatusStyle(packets == 0 ? "#b45309" : "#12a165"));
  _forwardStatusLabel->setText(QString("-> %1  %2 pkt / %3 KiB")
                                   .arg(_forwarder->targetDescription())
                                   .arg(packets)
                                   .arg(_forwarder->bytesForwarded() / 1024));
}

void MainWindow::onForwardingError(const QString& message)
{
  _forwardStatusLabel->setStyleSheet(forwardStatusStyle(message.contains("resumed") ? "#12a165" : "#e51837"));
  _forwardStatusLabel->setText(message);
}

// Each new link gets the vehicle's half of the conversation wired into the
// mirror. Our own half is connected once, in the constructor, since the
// receiver outlives every link.
void MainWindow::connectForwarding(MavlinkLink* link)
{
  connect(link, &MavlinkLink::bytesReceived, _forwarder, &MavlinkForwarder::forward);
}

void MainWindow::updateConnectionChrome(bool connected, const QString& statusText, const QString& colorHint)
{
  _linkConnected = connected;

  if (_linkStatusLabel)
  {
    _linkStatusLabel->setStyleSheet(AppTheme::connectionPillStyle(connected, colorHint));
    _linkStatusLabel->setText(statusText);
  }

  if (_headerConnPill)
  {
    _headerConnPill->setStyleSheet(AppTheme::connectionPillStyle(connected, colorHint));
    if (connected && _link)
    {
      _headerConnPill->setText(QString::fromUtf8("\u25CF  %1").arg(_link->description()));
    }
    else if (colorHint == "#c92b2b")
    {
      _headerConnPill->setText(QString::fromUtf8("\u25CF  Link Error"));
    }
    else if (colorHint == "#e6c200")
    {
      _headerConnPill->setText(QString::fromUtf8("\u25CF  Disconnected"));
    }
    else
    {
      _headerConnPill->setText(QString::fromUtf8("\u25CF  Offline"));
    }
  }

  updateSidebarPreflightCard();
}

void MainWindow::updateSidebarPreflightCard()
{
  if (!_sidebarStatusTitle || !_sidebarStatusDetail)
  {
    return;
  }

  const AppTheme::PresetInfo& info = AppTheme::presetInfo(_themePreset);
  const QString detailColor = info.darkChrome ? QStringLiteral("#94a3b8") : QStringLiteral("#6b7280");
  const QString idleTitleColor = info.darkChrome ? QStringLiteral("#f1f5f9") : QStringLiteral("#151e23");
  _sidebarStatusDetail->setStyleSheet(QStringLiteral("font-size: 11px; color: %1;").arg(detailColor));

  if (_criticalPreflightCount > 0)
  {
    _sidebarStatusTitle->setText(QString("Preflight Alerts (%1)").arg(_criticalPreflightCount));
    _sidebarStatusTitle->setStyleSheet("font-size: 12px; font-weight: 700; color: #e51837;");
    _sidebarStatusDetail->setText("Review critical items in Preflight & Diagnostic Log.");
  }
  else if (_linkConnected)
  {
    _sidebarStatusTitle->setText("Bench Link Active");
    _sidebarStatusTitle->setStyleSheet("font-size: 12px; font-weight: 700; color: #12a165;");
    _sidebarStatusDetail->setText("0 critical preflight alerts reported.");
  }
  else
  {
    _sidebarStatusTitle->setText("Waiting for Link");
    _sidebarStatusTitle->setStyleSheet(QStringLiteral("font-size: 12px; font-weight: 700; color: %1;").arg(idleTitleColor));
    _sidebarStatusDetail->setText("Click Connect... to open a serial, UDP, or TCP link.");
  }
}

void MainWindow::setLink(std::unique_ptr<MavlinkLink> link)
{
  if (_link)
  {
    _link->close();
  }
  _link = std::move(link);

  setConnectButtonsForLink(_link != nullptr);

  if (!_link)
  {
    updateConnectionChrome(false, "Not connected - click Connect...", "#e6c200");
    return;
  }

  connect(_link.get(), &MavlinkLink::bytesReceived, _receiver, &MavlinkReceiver::feed);
  connectForwarding(_link.get());
  connect(_receiver, &MavlinkReceiver::bytesToSend, _link.get(), &MavlinkLink::write);
  connect(_link.get(), &MavlinkLink::errorOccurred, this, &MainWindow::onLinkErrorOccurred);
  updateConnectionChrome(true, QString("Connected - %1").arg(_link->description()), "#2eb82e");
}

// Which of Connect/Disconnect is available. `connected` means a link is
// held and up: connecting again would drop it for a new one, which is what
// Disconnect is for, so Connect is out of reach until the link is let go
// or drops on its own.
void MainWindow::setConnectButtonsForLink(bool connected)
{
  _connectButton->setEnabled(!connected);
  _connectButton->setToolTip(connected
                                 ? QString("Already connected - press Disconnect first to change the link")
                                 : QString("Choose a serial port, UDP or TCP endpoint and connect"));
  _disconnectButton->setEnabled(_link != nullptr);
}

void MainWindow::onFirmwareVersionReceived(const QString& version)
{
  const QString shown = version.trimmed().isEmpty() ? QStringLiteral("--") : version.trimmed();
  _firmwareVersionLabel->setText(shown);
}

void MainWindow::onUuidVersionReceived(const QString& uuid)
{
  // A vehicle that leaves both fields zeroed reports an empty string;
  // showing "--" says "nothing was sent" rather than looking like a
  // label that failed to update.
  const QString shown = uuid.trimmed().isEmpty() ? QStringLiteral("--") : uuid.trimmed();
  _uuidVersionLabel->setText(shown);
  _uuidVersionLabel->setToolTip(uuid);
}

void MainWindow::onParamValueReceived(const QString& paramId, double value, quint8 paramType)
{
  Q_UNUSED(paramType)

  if (paramId != "SYS_HITL")
  {
    return;
  }
  const bool isSimulation = static_cast<int>(value) != 0;
  _vehicleModeLabel->setText(isSimulation ? "Simulation" : "Vehicle");
}

void MainWindow::onLinkErrorOccurred(const QString& message)
{
  // SerialLink and TcpLink emit this both for the drop and, once their
  // background retry loop succeeds, for the reconnect - color-code so a
  // glance tells which; anything else (e.g. the initial connect-dialog
  // failure path) still shows up here too, just without special coloring.
  QString color = "#c92b2b";
  bool connected = false;
  if (message.contains("reconnected"))
  {
    // Up again, on the link that is still held - back to Disconnect only.
    color = "#2eb82e";
    connected = true;
    setConnectButtonsForLink(true);
  }
  else if (message.contains("disconnected") || message.contains("retrying"))
  {
    // The link object is kept (it is retrying in the background), but the
    // communication is gone - so Connect is offered again, for connecting
    // somewhere else without having to press Disconnect first. Taking it
    // replaces this link, retry loop and all.
    color = message.contains("disconnected") ? "#e6c200" : color;
    setConnectButtonsForLink(false);
  }
  updateConnectionChrome(connected, message, color);
}

void MainWindow::onAttitudeIndicatorClicked()
{
  // "Consecutive" is what makes this a deliberate gesture rather than
  // something a user can reach by clicking the horizon now and again over a
  // session: the run has to be unbroken in time, so a gap longer than
  // kMaxGapMs starts it over from one.
  constexpr qint64 kMaxGapMs = 1500;
  constexpr int kClicksToUnlock = 10;

  if (_lastAttitudeClick.isValid() && _lastAttitudeClick.elapsed() > kMaxGapMs)
  {
    _attitudeClickCount = 0;
  }
  _lastAttitudeClick.restart();
  _attitudeClickCount++;

  if (_attitudeClickCount < kClicksToUnlock)
  {
    return;
  }
  _attitudeClickCount = 0;

  // The gesture opens the live flight view; the Advanced window (raw
  // PARAM_SET) hangs off that one rather than opening alongside it, since
  // it is a tool used while flying rather than a second place to start.
  if (!_vehicleUiWindow)
  {
    _vehicleUiWindow = new VehicleUiWindow(_receiver, this);
    _vehicleUiWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _vehicleUiWindow->show();
  _vehicleUiWindow->raise();
  _vehicleUiWindow->activateWindow();
}

void MainWindow::onConnectClicked()
{
  ConnectDialog dialog(this);
  if (dialog.exec() == QDialog::Accepted)
  {
    auto link = dialog.takeLink();
    if (link)
    {
      setLink(std::move(link));
    }
  }
}

void MainWindow::onDisconnectClicked()
{
  if (!_link)
  {
    return;
  }
  // Keep the description before setLink() destroys the link object.
  const QString description = _link->description();
  setLink(nullptr);
  updateConnectionChrome(false, QString("Disconnected - %1 released").arg(description), "#e6c200");
}

void MainWindow::onOpenInspectorClicked()
{
  if (!_inspectorWindow)
  {
    _inspectorWindow = new InspectorWindow(_inspector, this);
    _inspectorWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _inspectorWindow->show();
  _inspectorWindow->raise();
  _inspectorWindow->activateWindow();
}

void MainWindow::onOpenParameterViewerClicked()
{
  if (!_parameterViewerWindow)
  {
    _parameterViewerWindow = new ParameterViewerWindow(_receiver, _vehicleParamMetadata, this);
    _parameterViewerWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _parameterViewerWindow->show();
  _parameterViewerWindow->raise();
  _parameterViewerWindow->activateWindow();
}

void MainWindow::onOpenLogDownloadClicked()
{
  if (!_logDownloadWindow)
  {
    _logDownloadWindow = new LogDownloadWindow(_receiver, this);
    _logDownloadWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _logDownloadWindow->show();
  _logDownloadWindow->raise();
  _logDownloadWindow->activateWindow();
}

void MainWindow::onCalibrationClicked()
{
#if ATHENA_ENABLE_VIO_CALIBRATION
  calibration::Launcher::instance().open();
#endif
}

void MainWindow::onOpenULogViewerClicked()
{
  if (!_ulogViewerWindow)
  {
    _ulogViewerWindow = new ULogViewerWindow(this);
    _ulogViewerWindow->setAttribute(Qt::WA_DeleteOnClose, false);
  }
  _ulogViewerWindow->show();
  _ulogViewerWindow->raise();
  _ulogViewerWindow->activateWindow();
}

void MainWindow::onOpenFirmwareUpgradeClicked()
{
  if (!_firmwareUpgradeWindow)
  {
    _firmwareUpgradeWindow = new FirmwareUpgradeWindow(this);
    _firmwareUpgradeWindow->setAttribute(Qt::WA_DeleteOnClose, false);
    // The flash needs exclusive access to the board's serial port, and
    // SerialLink would otherwise keep re-opening it from its reconnect
    // loop, so drop the link entirely for the duration (the user
    // reconnects with Connect... afterwards).
    connect(_firmwareUpgradeWindow, &FirmwareUpgradeWindow::disconnectLinkRequested, this,
            [this]() { setLink(nullptr); });
  }
  _firmwareUpgradeWindow->show();
  _firmwareUpgradeWindow->raise();
  _firmwareUpgradeWindow->activateWindow();
}
