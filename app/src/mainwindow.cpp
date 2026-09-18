#include "mainwindow.h"

#include "connect_dialog.h"
#include "autopilot_tools_version.h"
#include "screen_scaling.h"

#include <QCheckBox>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QRegularExpressionValidator>
#include <QScrollArea>
#include <QSettings>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

namespace
{
// Wraps content in a plain bordered QFrame (no title bar) so each functional
// area of the window is visually outlined - previously every panel was
// packed edge-to-edge with no separation at all, making it hard to tell
// where one control group ended and the next began. A titled QGroupBox per
// panel was tried first, but the title bars' cumulative height pushed the
// window's minimum size past a full screen's height; a plain outline gives
// the same visual separation for a couple of pixels of overhead instead.
QFrame* outline(QWidget* content, QWidget* parent)
{
  auto* frame = new QFrame(parent);
  // Scoped to #moduleOutline (rather than a bare "QFrame" selector) so the
  // border only applies to this wrapper, not to any QFrame-derived widgets
  // nested inside the panel content. No background color: the app's text
  // colors assume the existing dark background, so an opaque light frame
  // background would make that text unreadable.
  frame->setObjectName("moduleOutline");
  frame->setStyleSheet("QFrame#moduleOutline { border: 1px solid #444444; border-radius: 3px; }");
  auto* frameLayout = new QVBoxLayout(frame);
  const int margin = ScreenScaling::scaled(4);
  frameLayout->setContentsMargins(margin, margin, margin, margin);
  frameLayout->setSpacing(ScreenScaling::scaled(6));
  frameLayout->addWidget(content);
  return frame;
}

// Each tool window gets its own colour, so the five buttons are told
// apart by where they are and what colour they are rather than by reading
// five similar labels. Firmware Upgrade is the red one deliberately: it is
// the only button here that can leave the vehicle unable to fly.
QString toolTileStyle(const QString& color)
{
  const QColor base(color);
  return QString("QPushButton { background-color: %1; color: #ffffff; border: none;"
                  " border-radius: %4px; padding: %5px %6px; font-size: %7px; font-weight: bold;"
                  " min-height: %8px; }"
                  "QPushButton:hover { background-color: %2; }"
                  "QPushButton:pressed { background-color: %3; }")
      .arg(base.name())
      .arg(base.lighter(118).name())
      .arg(base.darker(118).name())
      .arg(ScreenScaling::scaled(4))
      .arg(ScreenScaling::scaled(8))
      .arg(ScreenScaling::scaled(12))
      .arg(ScreenScaling::scaled(13))
      .arg(ScreenScaling::scaled(20));
}

// The label font sizes/paddings below are in screen pixels rather than
// points, so they have to be scaled for small screens explicitly - see
// screen_scaling.h.

// One "name: value" cell of the vehicle-info strip.
//
// The name is small and muted, the value is what the eye lands on. Three
// lines all set in the same loud blue read as three headings rather than
// as three readings, and the labels - which never change - were competing
// with the values, which are the point.
//
// An identity string is set monospaced: it is compared character by
// character against another one, and a proportional font makes that
// needlessly hard.
QString infoField(const QString& name, const QString& value, bool monospace = false)
{
  const QString shown = value.trimmed().isEmpty() ? QString("--") : value.toHtmlEscaped();
  return QString("<span style=\"font-size:%1px; color:#8fa3ad;\">%2</span>"
                 "<span style=\"font-size:%3px; font-weight:bold; color:#2e7dd7;%4\">&nbsp;%5</span>")
      .arg(ScreenScaling::scaled(11))
      .arg(name.toHtmlEscaped())
      .arg(ScreenScaling::scaled(monospace ? 14 : 16))
      .arg(monospace ? " font-family:monospace; letter-spacing:0.5px;" : "")
      .arg(shown);
}

// Padding only - the colours and sizes are carried by infoField()'s own
// markup, so that a value can be styled differently from its name.
QString infoFieldStyle()
{
  return QString("padding: %1px %2px;").arg(ScreenScaling::scaled(2)).arg(ScreenScaling::scaled(6));
}

// The forwarding target is remembered between runs: it is a fixed machine
// on a fixed subnet, and retyping an address every launch is the kind of
// friction that makes a feature go unused.
constexpr char kForwardAddressKey[] = "forwarding/address";
constexpr char kForwardPortKey[] = "forwarding/port";
constexpr char kForwardEnabledKey[] = "forwarding/enabled";

QSettings appSettings()
{
  // Same organization/application pair the ULog viewer already uses, so
  // everything lands in one settings file.
  return QSettings("autopilot_tools", "autopilot_tools");
}

QString linkStatusStyle(const QString& color = QString())
{
  QString style = QString("font-size: %1px; padding: %2px %3px;")
                      .arg(ScreenScaling::scaled(13))
                      .arg(ScreenScaling::scaled(2))
                      .arg(ScreenScaling::scaled(6));
  if (!color.isEmpty())
  {
    style += QString(" color: %1;").arg(color);
  }
  return style;
}
}  // namespace

MainWindow::MainWindow(std::unique_ptr<MavlinkLink> link, QWidget* parent)
  : QMainWindow(parent)
{
  // AUTOPILOT_TOOLS_VERSION is the git tag, from the CMake-generated
  // version.h. QLatin1String, not the bare pointer: arg() must pick the
  // QString overload for a value that is only ever ASCII.
  setWindowTitle(QString("Autopilot Tools (%1)").arg(QLatin1String(AUTOPILOT_TOOLS_VERSION)));

  _receiver = new MavlinkReceiver(this);
  connect(_receiver, &MavlinkReceiver::firmwareVersionReceived, this, &MainWindow::onFirmwareVersionReceived);
  connect(_receiver, &MavlinkReceiver::uuidVersionReceived, this, &MainWindow::onUuidVersionReceived);
  connect(_receiver, &MavlinkReceiver::paramValueReceived, this, &MainWindow::onParamValueReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, [this]() { _receiver->requestParam("SYS_HITL"); });

  _inspector = new MavlinkInspector(this);
  connect(_receiver, &MavlinkReceiver::messageReceived, _inspector, &MavlinkInspector::onMessageReceived);

  auto* central = new QWidget(this);
  auto* layout = new QVBoxLayout(central);

  // Only the legacy small-screen path re-arranges anything: there a phone in
  // portrait stacks the rows that sit side by side on the desktop, because
  // shrinking fonts alone cannot make the desktop arrangement fit. In
  // proportional-fit mode - what a phone actually runs - this is always
  // LeftToRight: the desktop layout is kept exactly as it is and scaled
  // down. See screen_scaling.h.
  const QBoxLayout::Direction rowDirection =
      ScreenScaling::preferVerticalStacking() ? QBoxLayout::TopToBottom : QBoxLayout::LeftToRight;

  // --- Top row: vehicle info | tool windows | attitude, each its own
  // outlined module so the info labels, the window-opening buttons, and the
  // attitude display don't read as one undifferentiated strip. ---
  auto* topRow = new QBoxLayout(rowDirection);

  auto* vehicleInfoWidget = new QWidget(central);
  // Two rows: the info strip and its buttons, then the UUID on a line of
  // its own underneath. It needs the whole width - 26 characters put next
  // to the buttons would either widen this module past the tools beside
  // it or be squeezed to nothing.
  auto* vehicleInfoColumn = new QVBoxLayout(vehicleInfoWidget);
  vehicleInfoColumn->setContentsMargins(0, 0, 0, 0);
  vehicleInfoColumn->setSpacing(ScreenScaling::scaled(2));

  auto* vehicleInfoLayout = new QBoxLayout(rowDirection);
  vehicleInfoLayout->setContentsMargins(0, 0, 0, 0);
  vehicleInfoColumn->addLayout(vehicleInfoLayout);

  _firmwareVersionLabel = new QLabel(infoField("Firmware Version", QString()), vehicleInfoWidget);
  _firmwareVersionLabel->setStyleSheet(infoFieldStyle());
  vehicleInfoLayout->addWidget(_firmwareVersionLabel);

  // A hairline between the readings, so two "name value" pairs side by
  // side do not run together into one phrase.
  const auto addFieldSeparator = [&]() {
    if (rowDirection != QBoxLayout::LeftToRight)
    {
      return;  // stacked, the line break already separates them
    }
    auto* line = new QFrame(vehicleInfoWidget);
    line->setFrameShape(QFrame::VLine);
    line->setStyleSheet("color: #3a4249;");
    vehicleInfoLayout->addWidget(line);
  };
  addFieldSeparator();

  _vehicleModeLabel = new QLabel(infoField("Mode", QString()), vehicleInfoWidget);
  _vehicleModeLabel->setStyleSheet(infoFieldStyle());
  vehicleInfoLayout->addWidget(_vehicleModeLabel);

  // The buttons are pushed to the far end rather than sitting wherever
  // the text before them happens to stop. The link status used to be in
  // this row, and it is a whole sentence that changes as the link does -
  // so the buttons moved under the cursor every time it did. It now has
  // the second row, beside the UUID.
  if (rowDirection == QBoxLayout::LeftToRight)
  {
    vehicleInfoLayout->addStretch();
  }

  _connectButton = new QPushButton("Connect...", vehicleInfoWidget);
  _connectButton->setMinimumWidth(ScreenScaling::scaled(96));
  connect(_connectButton, &QPushButton::clicked, this, &MainWindow::onConnectClicked);
  vehicleInfoLayout->addWidget(_connectButton);

  // Releases the serial port / UDP or TCP socket so another application can
  // take it over - closing the link is not enough on its own, since a
  // SerialLink or TcpLink left in place would keep retrying the open from
  // its reconnect timer and grab the device back.
  _disconnectButton = new QPushButton("Disconnect", vehicleInfoWidget);
  _disconnectButton->setMinimumWidth(ScreenScaling::scaled(96));
  _disconnectButton->setToolTip("Close the link and release the port for other applications");
  connect(_disconnectButton, &QPushButton::clicked, this, &MainWindow::onDisconnectClicked);
  vehicleInfoLayout->addWidget(_disconnectButton);

  // --- Second row: the identity string, and the link's state at the far
  // end of it. Both are about the connection rather than about the
  // flight, and neither has to move when the other changes. ---
  auto* vehicleInfoSecondRow = new QBoxLayout(rowDirection);
  vehicleInfoSecondRow->setContentsMargins(0, 0, 0, 0);
  vehicleInfoColumn->addLayout(vehicleInfoSecondRow);

  // Selectable, because an identity string exists to be copied into a
  // report.
  _uuidVersionLabel = new QLabel(infoField("UUID Version", QString(), /*monospace=*/true), vehicleInfoWidget);
  _uuidVersionLabel->setStyleSheet(infoFieldStyle());
  _uuidVersionLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
  vehicleInfoSecondRow->addWidget(_uuidVersionLabel);

  if (rowDirection == QBoxLayout::LeftToRight)
  {
    vehicleInfoSecondRow->addStretch();
  }

  _linkStatusLabel = new QLabel(vehicleInfoWidget);
  // Right-aligned under the buttons it describes, and allowed to wrap
  // rather than stretch the module: some of these messages are a
  // sentence long.
  _linkStatusLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  _linkStatusLabel->setWordWrap(true);
  _linkStatusLabel->setStyleSheet(linkStatusStyle());
  vehicleInfoSecondRow->addWidget(_linkStatusLabel);

  // --- Third row: the UDP mirror. It sits with the connection controls
  // because it is part of the same question - where this link's traffic
  // goes - rather than being a tool of its own. ---
  _forwarder = new MavlinkForwarder(this);
  connect(_forwarder, &MavlinkForwarder::errorOccurred, this, &MainWindow::onForwardingError);
  // The half of the conversation we generate. The vehicle's half is hooked
  // up per link, in connectForwarding().
  connect(_receiver, &MavlinkReceiver::bytesToSend, _forwarder, &MavlinkForwarder::forward);
  vehicleInfoColumn->addWidget(buildForwardingRow(vehicleInfoWidget));

  topRow->addWidget(outline(vehicleInfoWidget, central));

  auto* toolsWidget = new QWidget(central);
  // Two columns rather than one long strip of identical buttons: five
  // side by side made each one narrow and all of them look the same, so
  // finding the one you want meant reading every label.
  auto* toolsLayout = new QGridLayout(toolsWidget);
  toolsLayout->setContentsMargins(0, 0, 0, 0);
  toolsLayout->setHorizontalSpacing(ScreenScaling::scaled(6));
  toolsLayout->setVerticalSpacing(ScreenScaling::scaled(6));

  struct ToolEntry
  {
    const char* label;
    const char* color;
    void (MainWindow::*slot)();
  };
  static const ToolEntry kTools[] = {
    { "MAVLink Inspector", "#1565c0", &MainWindow::onOpenInspectorClicked },
    { "Parameter Viewer", "#00695c", &MainWindow::onOpenParameterViewerClicked },
    { "Log Download", "#4527a0", &MainWindow::onOpenLogDownloadClicked },
    { "ULog Viewer", "#ef6c00", &MainWindow::onOpenULogViewerClicked },
    { "Firmware Upgrade", "#c62828", &MainWindow::onOpenFirmwareUpgradeClicked },
  };

  // Stacked on a phone-shaped screen, side by side otherwise.
  const int columns = (rowDirection == QBoxLayout::TopToBottom) ? 1 : 2;
  int index = 0;
  for (const ToolEntry& tool : kTools)
  {
    auto* button = new QPushButton(tool.label, toolsWidget);
    button->setStyleSheet(toolTileStyle(tool.color));
    button->setCursor(Qt::PointingHandCursor);
    button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    connect(button, &QPushButton::clicked, this, tool.slot);
    toolsLayout->addWidget(button, index / columns, index % columns);
    ++index;
  }
  // The odd one out spans the empty cell beside it, so the block ends on a
  // straight edge instead of a gap.
  if (columns == 2 && (index % columns) != 0)
  {
    toolsLayout->addWidget(toolsLayout->itemAtPosition((index - 1) / columns, (index - 1) % columns)->widget(),
                            (index - 1) / columns, 0, 1, columns);
  }

  topRow->addWidget(outline(toolsWidget, central));

  _attitudeIndicator = new AttitudeIndicator(_receiver, central);
  connect(_attitudeIndicator, &AttitudeIndicator::clicked, this, &MainWindow::onAttitudeIndicatorClicked);
  topRow->addWidget(outline(_attitudeIndicator, central));
  if (rowDirection == QBoxLayout::LeftToRight)
  {
    // Only useful while the row runs horizontally - stacked, this would
    // just be dead vertical space above the panels.
    topRow->addStretch();
  }

  layout->addLayout(topRow);

  // --- Middle row: left column (telemetry/params) | right column (ESC
  // transfer/motor test), each panel outlined as its own module. ---
  auto* middleRow = new QBoxLayout(rowDirection);

  auto* leftColumn = new QVBoxLayout;
  _statusPanel = new StatusPanel(_receiver, central);
  // Fetched from the vehicle as soon as one is seen, so the parameter
  // panel below and the Parameter Viewer both describe parameters the way
  // the firmware that is running does - see VehicleParamMetadata.
  _vehicleParamMetadata = new VehicleParamMetadata(_receiver, this);

  _paramPanel = new ParamPanel(_receiver, _vehicleParamMetadata, central);
  leftColumn->addWidget(outline(_statusPanel, central));
  leftColumn->addWidget(outline(_paramPanel, central));
  middleRow->addLayout(leftColumn);

  auto* rightColumn = new QVBoxLayout;
  _escFileTransferPanel = new EscFileTransferPanel(_receiver, central);
  _motorTestPanel = new MotorTestPanel(_receiver, central);
  rightColumn->addWidget(outline(_escFileTransferPanel, central));
  rightColumn->addWidget(outline(_motorTestPanel, central));
  middleRow->addLayout(rightColumn);

  layout->addLayout(middleRow);

  // --- Bottom row: console | status messages, each its own module. ---
  auto* bottomRow = new QBoxLayout(rowDirection);
  _consolePanel = new ConsolePanel(_receiver, central);
  bottomRow->addWidget(outline(_consolePanel, central), /*stretch=*/1);

  _statusTextPanel = new StatusTextPanel(_receiver, central);
  bottomRow->addWidget(outline(_statusTextPanel, central), /*stretch=*/1);

  layout->addLayout(bottomRow, /*stretch=*/1);

  // Outlining every panel in its own QGroupBox (above) means the content's
  // combined minimum size can easily exceed a real screen's work area -
  // without this, QMainWindow refuses to shrink below that combined minimum,
  // which makes the window unresizable/unmaximizable in any useful sense
  // once there are enough panels. A QScrollArea decouples "window's minimum
  // size" from "content's natural size": the window can be resized/maximized
  // freely, and content that doesn't fit simply scrolls instead of forcing
  // the window open.
  //
  // main.cpp then takes this scroll area back out again, on every screen:
  // ScreenScaling::fitContentToWindow() lays the content out at the size it
  // needs and scales it onto the window, so it is all visible at once
  // rather than cut off at the right and bottom. The scroll area stays here
  // for any caller that shows the window without that. See
  // screen_scaling.h.
  auto* scrollArea = new QScrollArea(this);
  scrollArea->setWidget(central);
  scrollArea->setWidgetResizable(true);
  setCentralWidget(scrollArea);

  setLink(std::move(link));
}

// "[x] Forward to [192.168.1.6] : [14550]   <status>" on one line. Kept to
// a single row so it reads as one setting rather than as a panel: it is
// off and irrelevant most of the time.
QWidget* MainWindow::buildForwardingRow(QWidget* parent)
{
  auto* row = new QWidget(parent);
  auto* layout = new QHBoxLayout(row);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(ScreenScaling::scaled(4));

  _forwardEnableCheck = new QCheckBox("Forward to", row);
  _forwardEnableCheck->setToolTip(
      "Send a copy of this link's MAVLink traffic to another machine over UDP.\n"
      "One-way: nothing coming back on that socket is sent to the vehicle.\n"
      "A broadcast address (e.g. 192.168.1.255) reaches every machine on that subnet.");
  layout->addWidget(_forwardEnableCheck);

  auto settings = appSettings();

  _forwardAddressEdit = new QLineEdit(settings.value(kForwardAddressKey, "192.168.1.255").toString(), row);
  _forwardAddressEdit->setMinimumWidth(ScreenScaling::scaled(110));
  // A literal address only - MavlinkForwarder does not resolve hostnames.
  // The validator is deliberately loose (it has to accept a half-typed
  // address); setTarget() is what actually decides if it parses.
  _forwardAddressEdit->setValidator(
      new QRegularExpressionValidator(QRegularExpression("[0-9a-fA-F.:]{0,45}"), _forwardAddressEdit));
  _forwardAddressEdit->setPlaceholderText("192.168.1.6");
  layout->addWidget(_forwardAddressEdit);

  layout->addWidget(new QLabel(":", row));

  _forwardPortSpin = new QSpinBox(row);
  _forwardPortSpin->setRange(1, 65535);
  _forwardPortSpin->setValue(settings.value(kForwardPortKey, 14550).toInt());
  layout->addWidget(_forwardPortSpin);

  _forwardStatusLabel = new QLabel(row);
  _forwardStatusLabel->setStyleSheet(linkStatusStyle());
  layout->addWidget(_forwardStatusLabel);
  layout->addStretch();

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
    _forwardStatusLabel->setStyleSheet(linkStatusStyle());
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
    _forwardStatusLabel->setStyleSheet(linkStatusStyle("#c92b2b"));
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
  _forwardStatusLabel->setStyleSheet(linkStatusStyle("#2eb82e"));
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
  _forwardStatusLabel->setStyleSheet(linkStatusStyle(packets == 0 ? "#e6c200" : "#2eb82e"));
  _forwardStatusLabel->setText(QString("-> %1  %2 pkt / %3 KiB")
                                   .arg(_forwarder->targetDescription())
                                   .arg(packets)
                                   .arg(_forwarder->bytesForwarded() / 1024));
}

void MainWindow::onForwardingError(const QString& message)
{
  _forwardStatusLabel->setStyleSheet(linkStatusStyle(message.contains("resumed") ? "#2eb82e" : "#c92b2b"));
  _forwardStatusLabel->setText(message);
}

// Each new link gets the vehicle's half of the conversation wired into the
// mirror. Our own half is connected once, in the constructor, since the
// receiver outlives every link.
void MainWindow::connectForwarding(MavlinkLink* link)
{
  connect(link, &MavlinkLink::bytesReceived, _forwarder, &MavlinkForwarder::forward);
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
    _linkStatusLabel->setStyleSheet(linkStatusStyle("#e6c200"));
    _linkStatusLabel->setText("Not connected. Select Connect... to refresh ports and connect.");
    return;
  }

  connect(_link.get(), &MavlinkLink::bytesReceived, _receiver, &MavlinkReceiver::feed);
  connectForwarding(_link.get());
  connect(_receiver, &MavlinkReceiver::bytesToSend, _link.get(), &MavlinkLink::write);
  connect(_link.get(), &MavlinkLink::errorOccurred, this, &MainWindow::onLinkErrorOccurred);
  _linkStatusLabel->setStyleSheet(linkStatusStyle("#2eb82e"));
  _linkStatusLabel->setText(QString("Connected - %1").arg(_link->description()));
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
  _firmwareVersionLabel->setText(infoField("Firmware Version", version));
}

void MainWindow::onUuidVersionReceived(const QString& uuid)
{
  // A vehicle that leaves both fields zeroed reports an empty string;
  // showing "--" says "nothing was sent" rather than looking like a
  // label that failed to update.
  _uuidVersionLabel->setText(infoField("UUID Version", uuid, /*monospace=*/true));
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
  _vehicleModeLabel->setText(infoField("Mode", isSimulation ? "Simulation" : "Vehicle"));
}

void MainWindow::onLinkErrorOccurred(const QString& message)
{
  // SerialLink and TcpLink emit this both for the drop and, once their
  // background retry loop succeeds, for the reconnect - color-code so a
  // glance tells which; anything else (e.g. the initial connect-dialog
  // failure path) still shows up here too, just without special coloring.
  QString color = "#c92b2b";
  if (message.contains("reconnected"))
  {
    // Up again, on the link that is still held - back to Disconnect only.
    color = "#2eb82e";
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
  _linkStatusLabel->setStyleSheet(linkStatusStyle(color));
  _linkStatusLabel->setText(message);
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
  _linkStatusLabel->setStyleSheet(linkStatusStyle("#e6c200"));
  _linkStatusLabel->setText(QString("Disconnected - %1 released").arg(description));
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
