#include "ulog_replay_overlays.h"

#include "math_constants.h"

#include <QGridLayout>
#include <QIcon>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QScrollArea>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace
{
const QColor kInk(230, 242, 243);
const QColor kMuted(170, 192, 195);
const QColor kAccent(121, 240, 201);
const QColor kWarning(255, 201, 116);
const QColor kGlass(13, 23, 27, 221);
const QColor kBorder(150, 185, 190, 92);
constexpr int kRcCardHeight = 58;
constexpr int kRcCardGap = 4;

int rcColumns(int width)
{
  // Leave room for the vertical scrollbar before choosing the column count.
  return std::clamp((width - 20) / 87, 1, 3);
}

void setTextStyle(QPainter& painter, int pixels, bool bold = false)
{
  QFont font = painter.font();
  font.setPixelSize(pixels);
  font.setBold(bold);
  painter.setFont(font);
}

void drawPanel(QPainter& painter, const QRectF& rect)
{
  painter.setPen(QPen(kBorder, 1));
  painter.setBrush(kGlass);
  painter.drawRoundedRect(rect, 7, 7);
}

QString number(double value, int precision)
{
  if (!std::isfinite(value))
  {
    return QStringLiteral("—");
  }
  const double roundedZero = 0.5 * std::pow(10.0, -precision);
  return QString::number(std::abs(value) < roundedZero ? 0.0 : value, 'f', precision);
}

void drawReadout(QPainter& painter, const QRectF& box, const QString& title, double value, const QString& unit)
{
  drawPanel(painter, box);
  const QRectF text = box.adjusted(11, 0, -8, 0);
  setTextStyle(painter, 10, true);
  painter.setPen(kMuted);
  painter.drawText(QRectF(text.left(), box.top() + 5, text.width(), 14), Qt::AlignLeft | Qt::AlignVCenter, title);

  double displayValue = value;
  QString displayUnit = unit;
  const bool kilometres = unit == "m" && std::abs(value) >= 1000.0;
  if (kilometres)
  {
    displayValue /= 1000.0;
    displayUnit = "km";
  }

  const QString reading = number(displayValue, kilometres ? 2 : (std::abs(displayValue) >= 100.0 ? 0 : 1));
  setTextStyle(painter, 21, true);
  painter.setPen(std::isfinite(value) ? kAccent : kMuted);
  const QRectF valueBox(text.left(), box.top() + 19, text.width(), 26);
  painter.drawText(valueBox, Qt::AlignLeft | Qt::AlignVCenter, reading);

  setTextStyle(painter, 10);
  painter.setPen(kMuted);
  painter.drawText(QRectF(text.left(), box.bottom() - 19, text.width(), 14), Qt::AlignLeft | Qt::AlignVCenter,
                   displayUnit);
}

void drawHorizon(QPainter& painter, const ULogReplayState& state)
{
  constexpr double radius = 58.0;
  const QRectF bounds(-radius, -radius, 2 * radius, 2 * radius);
  painter.save();
  QPainterPath disk;
  disk.addEllipse(bounds);
  painter.setClipPath(disk);
  if (state.hasAttitude)
  {
    painter.rotate(-state.rollDeg);
    const double horizon = std::clamp(state.pitchDeg, -90.0, 90.0) * radius / 90.0;
    painter.fillRect(QRectF(-180, -180, 360, 180 + horizon), QColor(39, 109, 155, 227));
    painter.fillRect(QRectF(-180, horizon, 360, 180 - horizon), QColor(146, 109, 57, 239));
    painter.setPen(QPen(kInk, 1.6));
    painter.drawLine(QPointF(-150, horizon), QPointF(150, horizon));
    painter.setPen(QPen(QColor(234, 244, 243, 170), 1));
    for (int step : { -30, -20, -10, 10, 20, 30 })
    {
      const double y = horizon + step * 1.18;
      const double half = step % 20 == 0 ? 23 : 13;
      painter.drawLine(QPointF(-half, y), QPointF(half, y));
    }
  }
  else
  {
    painter.fillRect(bounds, kGlass);
  }
  painter.restore();

  painter.setBrush(Qt::NoBrush);
  painter.setPen(QPen(kBorder, 1.5));
  painter.drawEllipse(bounds);
  if (!state.hasAttitude)
  {
    setTextStyle(painter, 11, true);
    painter.setPen(kMuted);
    painter.drawText(bounds, Qt::AlignCenter, "NO ATTITUDE");
    return;
  }

  // Fixed aircraft reference over the moving pitch ladder.
  QPolygonF aircraft;
  aircraft << QPointF(0, -19) << QPointF(6, -3) << QPointF(27, 7) << QPointF(27, 11)
           << QPointF(7, 8) << QPointF(5, 18) << QPointF(-5, 18) << QPointF(-7, 8)
           << QPointF(-27, 11) << QPointF(-27, 7) << QPointF(-6, -3);
  painter.setBrush(kInk);
  painter.setPen(QPen(QColor(12, 26, 29, 190), 1.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  painter.drawPolygon(aircraft);
}

void drawCompass(QPainter& painter, const ULogReplayState& state)
{
  constexpr double radius = 83.0;
  const QRectF ring(-radius, -radius, 2 * radius, 2 * radius);
  painter.setPen(QPen(kGlass, 11));
  painter.setBrush(Qt::NoBrush);
  painter.drawEllipse(ring);
  painter.setPen(QPen(state.hasAttitude ? kAccent : kBorder, 2.0));
  painter.drawArc(ring, 19 * 16, 142 * 16);
  painter.drawArc(ring, 199 * 16, 142 * 16);

  if (!state.hasAttitude)
  {
    return;
  }

  setTextStyle(painter, 12, true);
  for (int bearing = 0; bearing < 360; bearing += 15)
  {
    const double angle = (bearing - state.yawDeg) * PI / 180.0;
    const QPointF outward(std::sin(angle), -std::cos(angle));
    const bool cardinal = bearing % 90 == 0;
    painter.setPen(QPen(bearing == 0 ? kAccent : kInk, cardinal ? 2.5 : 1.25));
    painter.drawLine(outward * (cardinal ? 79 : 81), outward * 88);
    if (cardinal)
    {
      const QPointF label = outward * 70;
      static const char* const directions[] = { "N", "E", "S", "W" };
      painter.drawText(QRectF(label.x() - 9, label.y() - 9, 18, 18), Qt::AlignCenter, directions[bearing / 90]);
    }
  }
  if (std::isfinite(state.bearingToHomeDeg))
  {
    const double angle = (state.bearingToHomeDeg - state.yawDeg) * PI / 180.0;
    const QPointF marker(std::sin(angle) * radius, -std::cos(angle) * radius);
    painter.setPen(Qt::NoPen);
    painter.setBrush(kAccent);
    painter.drawEllipse(marker, 8, 8);
    setTextStyle(painter, 10, true);
    painter.setPen(kGlass);
    painter.drawText(QRectF(marker.x() - 8, marker.y() - 8, 16, 16), Qt::AlignCenter, "H");
  }
}

void drawHeading(QPainter& painter, const ULogReplayState& state)
{
  const QRectF chip(-28, -110, 56, 22);
  drawPanel(painter, chip);
  setTextStyle(painter, 14, true);
  painter.setPen(state.hasAttitude ? kAccent : kMuted);
  const int heading = (static_cast<int>(std::lround(std::fmod(state.yawDeg, 360.0))) + 360) % 360;
  painter.drawText(chip, Qt::AlignCenter,
                   state.hasAttitude ? QString("%1°").arg(heading, 3, 10, QChar('0')) : QStringLiteral("—"));
}

QString gpsText(const ULogReplayState& state)
{
  switch (state.gpsFixType)
  {
    case 2: return "2D fix";
    case 3: return "3D fix";
    case 4: return "DGPS";
    case 5: return "RTK float";
    case 6: return "RTK fixed";
    case 7:
    case 8: return "GPS fix";
    case 0:
    case 1: return "No fix";
    default: return state.hasPosition ? "Position" : QStringLiteral("—");
  }
}

void drawBattery(QPainter& painter, const QPointF& centre, double percent)
{
  const QRectF body(centre.x() - 9, centre.y() - 4, 15, 8);
  painter.setPen(QPen(kMuted, 1));
  painter.setBrush(Qt::NoBrush);
  painter.drawRoundedRect(body, 1, 1);
  painter.drawLine(QPointF(body.right() + 2, centre.y() - 1.5), QPointF(body.right() + 2, centre.y() + 1.5));
  if (std::isfinite(percent))
  {
    painter.fillRect(QRectF(body.left() + 2, body.top() + 2, 11 * percent / 100.0, 4),
                     percent < 20.0 ? kWarning : kAccent);
  }
}

void drawSignal(QPainter& painter, const QPointF& centre, double percent)
{
  for (int bar = 0; bar < 4; ++bar)
  {
    const int height = 3 + 2 * bar;
    const QColor color = percent > 25.0 * bar ? kAccent : kBorder;
    painter.fillRect(QRectF(centre.x() - 8 + bar * 4, centre.y() + 4 - height, 2.5, height), color);
  }
}
}  // namespace

QString flightViewStyleSheet()
{
  return R"(
    QWidget#replayContent, QFrame#replayHeader, QFrame#replayTransport {
      background: #101a1e;
    }
    QFrame#replayHeader { border-bottom: 1px solid #30484e; }
    QFrame#replayTransport { border-top: 1px solid #30484e; }
    QGroupBox#liveMission {
      background: #142126;
      border: 1px solid #39565d;
      margin-top: 11px;
      color: #e6f2f3;
    }
    QGroupBox#liveMission::title { subcontrol-origin: margin; left: 8px; }
    QFrame#replayTools, QFrame#replayMessagePanel, QScrollArea#replayPreferences, QLabel#replayMapNotice,
    QWidget#replayRcPanel {
      background: rgba(13, 23, 27, 234);
      border: 1px solid #46646a;
      border-radius: 7px;
    }
    QWidget#replayPreferenceFields { background: #142126; }
    QScrollArea#replayPreferences QScrollBar:vertical, QListView#replayMessages QScrollBar:vertical,
    QScrollArea#replayRcScroll QScrollBar:vertical {
      background: #142126; width: 8px;
    }
    QScrollArea#replayPreferences QScrollBar::handle:vertical, QListView#replayMessages QScrollBar::handle:vertical,
    QScrollArea#replayRcScroll QScrollBar::handle:vertical {
      background: #46646a; min-height: 18px; border-radius: 3px;
    }
    QScrollArea#replayPreferences QScrollBar::add-line:vertical, QListView#replayMessages QScrollBar::add-line:vertical,
    QScrollArea#replayRcScroll QScrollBar::add-line:vertical, QScrollArea#replayRcScroll QScrollBar::sub-line:vertical,
    QScrollArea#replayPreferences QScrollBar::sub-line:vertical, QListView#replayMessages QScrollBar::sub-line:vertical {
      height: 0;
    }
    QLabel, QCheckBox { color: #e6f2f3; }
    QLabel#replayMapNotice { color: #ffc974; padding: 5px 12px; }
    QLabel#replayMessageTitle, QLabel#replayRcTitle { font-weight: bold; }
    QScrollArea#replayRcScroll, QWidget#replayRcGrid { background: transparent; border: none; }
    QLabel#replayMessagePlaceholder { color: #aac0c3; }
    QListView#replayMessages {
      background: transparent;
      border: none;
      color: #e6f2f3;
    }
    QListView#replayMessages::item { padding: 2px; }
    QListView#replayMessages::item:selected { background: #28434a; }
    QPushButton, QToolButton, QComboBox {
      background: #17282e;
      border: 1px solid #39565d;
      border-radius: 5px;
      color: #e6f2f3;
      padding: 5px 9px;
    }
    QToolButton { background: transparent; border: 1px solid transparent; padding: 4px; }
    QPushButton:hover, QToolButton:hover, QComboBox:hover { background: #28434a; }
    QPushButton:focus, QToolButton:focus, QComboBox:focus { border-color: #79f0c9; }
    QPushButton:checked, QToolButton:checked, QPushButton#replayPlay {
      background: #79f0c9; border-color: #79f0c9; color: #102621;
    }
    QPushButton#replayPlay:hover { background: #a3f5dc; }
    QPushButton:disabled, QPushButton#replayPlay:disabled { background: #202f33; border-color: #39565d; color: #9ab0b3; }
    QComboBox { padding-right: 21px; }
    QComboBox QAbstractItemView { background: #17282e; color: #e6f2f3; selection-background-color: #28434a; }
    QSlider::groove:horizontal { height: 4px; background: #3b565c; border-radius: 2px; }
    QSlider::sub-page:horizontal { background: #79f0c9; border-radius: 2px; }
    QSlider::handle:horizontal { background: #d2f6eb; width: 12px; margin: -4px 0; border-radius: 6px; }
    QSlider::handle:horizontal:focus { border: 1px solid #79f0c9; }
    QSlider::handle:horizontal:disabled { background: #5d7478; }
  )";
}

QColor flightMessageColor(char level)
{
  if ((level >= '0' && level <= '3') || level == 'E')
  {
    return QColor("#ff9c9c");
  }
  if (level == '4' || level == '5' || level == 'W')
  {
    return kWarning;
  }
  return kInk;
}

QToolButton* makeFlightMapTool(QWidget* parent, FlightMapTool tool, const QString& text, const QString& hint)
{
  auto* button = new QToolButton(parent);
  QPixmap icon(48, 48);
  icon.setDevicePixelRatio(2.0);
  icon.fill(Qt::transparent);
  QPainter painter(&icon);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.setPen(QPen(QColor(195, 237, 228), 1.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  switch (tool)
  {
    case FlightMapTool::Vehicle:
      painter.drawEllipse(QPointF(12, 12), 6, 6);
      painter.drawLine(12, 3, 12, 8);
      painter.drawLine(12, 16, 12, 21);
      painter.drawLine(3, 12, 8, 12);
      painter.drawLine(16, 12, 21, 12);
      break;
    case FlightMapTool::Track:
      painter.drawPolyline(QPolygonF() << QPointF(5, 18) << QPointF(10, 8) << QPointF(15, 15) << QPointF(19, 5));
      painter.drawEllipse(QPointF(5, 18), 1.5, 1.5);
      painter.drawEllipse(QPointF(19, 5), 1.5, 1.5);
      break;
    case FlightMapTool::Measure:
      painter.translate(12, 12);
      painter.rotate(-36);
      painter.drawRoundedRect(QRectF(-9, -4, 18, 8), 1, 1);
      for (int x : { -5, 0, 5 })
      {
        painter.drawLine(x, -4, x, x == 0 ? 1 : -1);
      }
      break;
    case FlightMapTool::Coordinates:
      {
        QPainterPath pin;
        pin.moveTo(12, 21);
        pin.cubicTo(10, 17, 5, 13, 5, 9);
        pin.cubicTo(5, 1, 19, 1, 19, 9);
        pin.cubicTo(19, 13, 14, 17, 12, 21);
        painter.drawPath(pin);
        painter.drawEllipse(QPointF(12, 9), 2, 2);
      }
      break;
  }
  painter.end();
  button->setIcon(QIcon(icon));
  button->setIconSize(QSize(21, 21));
  button->setText(text);
  button->setToolTip(hint);
  button->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
  button->setFocusPolicy(Qt::StrongFocus);
  button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  return button;
}
FlightOverlayGeometry flightOverlayGeometry(const ULogMapWidget* map, const QWidget* mapTools,
                                              const ULogReplayRcPanel* rcPanel, bool showMessages)
{
  FlightOverlayGeometry result;
  constexpr int margin = 9;
  constexpr int stripHeight = 18;
  const int width = map->width();
  const int bottom = map->height() - stripHeight - margin;
  const bool tilted = map->viewMode() == ULogMapWidget::Tilted3D;
  const int rcWidth = rcPanel ? std::clamp(width / 4, 142, 320) : 0;
  const int rcLeft = width - margin - rcWidth;
  if (rcPanel)
  {
    const int firstClearRow = showMessages ? (tilted ? 89 : 42) + 76 : 42;
    const int rcHeight = std::min({ rcPanel->preferredHeight(rcWidth), 290, std::max(64, bottom - firstClearRow) });
    result.rcPanel = QRect(rcLeft, bottom - rcHeight, rcWidth, rcHeight);
  }

  const int availableHeight = std::max(110, bottom - 52);
  const int hudRightLimit = rcPanel ? rcLeft - margin : width - margin;
  const int hudWidth = std::max(0, std::min({ std::clamp(width * 49 / 100, 340, 620), hudRightLimit - margin,
                                              availableHeight * 440 / 204 }));
  const int hudHeight = hudWidth * 204 / 440;
  const int hudLeft = std::min((width - hudWidth) / 2, hudRightLimit - hudWidth);
  result.hud = QRect(hudLeft, bottom - hudHeight, hudWidth, hudHeight);

  const int halfAvailable = (hudLeft - 2 * margin - 5) / 2;
  const int stickWidth = std::min({ 133, halfAvailable, (bottom - 46) / 2 });
  if (stickWidth >= 62)
  {
    const int stickHeight = stickWidth + 12;
    result.leftStick = QRect(margin, bottom - stickHeight, stickWidth, stickHeight);
    result.rightStick = QRect(margin + stickWidth + 5, bottom - stickHeight, stickWidth, stickHeight);
  }

  if (showMessages)
  {
    int leftLimit = mapTools->geometry().right() + margin;
    int messageBottom = result.hud.top() - margin;
    int messageTop = tilted ? 89 : 42;
    int messageRight = width - margin;
    if (rcPanel)
    {
      const int rcTop = result.rcPanel.top() - margin;
      messageBottom = std::min(messageBottom, rcTop);
      if (messageBottom - messageTop < 70)
      {
        leftLimit = rcLeft;
        messageBottom = rcTop;
      }
    }
    if (messageBottom - messageTop < 60 && (!tilted || messageRight - leftLimit >= 185))
    {
      messageTop = 42;
      if (tilted)
      {
        messageRight -= 83;
      }
    }
    const int messageWidth = std::min(std::clamp(width / 3, 265, 450), messageRight - leftLimit);
    const int messageHeight = std::max(1, std::min(std::clamp(map->height() * 2 / 5, 115, 210),
                                                  messageBottom - messageTop));
    result.messages = QRect(messageRight - messageWidth, messageTop, messageWidth, messageHeight);
  }
  return result;
}

ULogReplayHud::ULogReplayHud(QWidget* parent) : QWidget(parent)
{
  setAttribute(Qt::WA_TransparentForMouseEvents);
}

void ULogReplayHud::setState(const ULogReplayState& state)
{
  _state = state;
  update();
}

void ULogReplayHud::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  const double scale = std::min(width() / 440.0, height() / 204.0);
  painter.translate(width() / 2.0, height() * 0.55);
  painter.scale(scale, scale);

  drawReadout(painter, QRectF(-215, -65, 112, 65),
              _state.altitudeFromHome ? "ALT ABOVE HOME" : "ALT Δ FROM START", _state.relativeAltMeters, "m");
  drawReadout(painter, QRectF(-215, 6, 112, 65), "VERTICAL SPEED", _state.climbRate, "m/s");
  drawReadout(painter, QRectF(103, -65, 112, 65),
              _state.distanceFromHome ? "DIST FROM HOME" : "DIST FROM START", _state.distanceMeters, "m");
  drawReadout(painter, QRectF(103, 6, 112, 65), "GROUND SPEED", _state.groundSpeed, "m/s");
  drawCompass(painter, _state);
  drawHorizon(painter, _state);
  drawHeading(painter, _state);
}

ULogReplayStatus::ULogReplayStatus(QWidget* parent) : QWidget(parent)
{
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
  setAccessibleName("Replay telemetry");
}

void ULogReplayStatus::setState(const ULogReplayState& state)
{
  _state = state;
  update();
}

void ULogReplayStatus::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);

  const QString unknown = QStringLiteral("—");
  const QString columns[] = { "FLIGHT MODE", "VEHICLE", "GPS", "BATTERY", _state.rcRssi >= 0 ? "RC RSSI" : "RC SIGNAL" };
  QString gps = gpsText(_state);
  if (_state.satellites >= 0 && width() >= 525)
  {
    gps += QString(" · %1 sats").arg(_state.satellites);
  }
  QString vehicle = _state.armed == 0 ? "Disarmed" : unknown;
  QColor vehicleColor = kInk;
  if (_state.armed == 1)
  {
    vehicle = "Armed";
    vehicleColor = kAccent;
  }
  else if (_state.readyToArm >= 0)
  {
    vehicle = _state.readyToArm == 1 ? "Ready" : "Not ready";
    vehicleColor = _state.readyToArm == 1 ? kAccent : kWarning;
  }
  const QString values[] = {
    _state.hasMode ? _state.modeName : unknown,
    vehicle,
    gps,
    std::isfinite(_state.batteryPercent) ? number(_state.batteryPercent, 0) + "%" : unknown,
    _state.rcRssi >= 0 ? QString::number(_state.rcRssi)
                       : (std::isfinite(_state.rcPercent) ? number(_state.rcPercent, 0) + "%" : unknown),
  };
  const QColor colors[] = { kInk, vehicleColor,
                             _state.gpsFixType >= 3 ? kAccent : (_state.gpsFixType >= 0 ? kWarning : kInk),
                             _state.batteryPercent < 20 ? kWarning : kInk, kInk };

  const int columnWidth = std::min(width() / 5, 150);
  const int left = (width() - columnWidth * 5) / 2;
  for (int column = 0; column < 5; ++column)
  {
    const int x = left + column * columnWidth;
    if (column > 0)
    {
      painter.setPen(QColor(130, 173, 180, 65));
      painter.drawLine(x, 10, x, height() - 10);
    }
    setTextStyle(painter, columnWidth >= 75 ? 9 : 8, true);
    painter.setPen(kMuted);
    painter.drawText(QRect(x, 3, columnWidth, height() / 2 - 2), Qt::AlignCenter,
                     painter.fontMetrics().elidedText(columns[column], Qt::ElideRight, columnWidth - 4));
    setTextStyle(painter, columnWidth >= 75 ? 14 : 11, true);
    painter.setPen(colors[column]);
    const QRect valueBox(x, height() / 2 - 1, columnWidth, height() / 2 - 2);
    if (columnWidth >= 75 && (column == 3 || (column == 4 && _state.rcRssi < 0)))
    {
      const int textWidth = painter.fontMetrics().horizontalAdvance(values[column]);
      const int iconX = (valueBox.left() + valueBox.right() - textWidth) / 2 - 1;
      const QPointF iconCentre(iconX, valueBox.center().y());
      painter.save();
      if (column == 3)
      {
        drawBattery(painter, iconCentre, _state.batteryPercent);
      }
      else
      {
        drawSignal(painter, iconCentre, _state.rcPercent);
      }
      painter.restore();
      painter.drawText(valueBox.adjusted(iconX + 14 - x, 0, 0, 0),
                       Qt::AlignVCenter | Qt::AlignLeft, values[column]);
    }
    else
    {
      painter.drawText(valueBox, Qt::AlignCenter,
                       painter.fontMetrics().elidedText(values[column], Qt::ElideRight, columnWidth - 4));
    }
  }
}

ULogReplayRcPanel::ULogReplayRcPanel(QWidget* parent) : QWidget(parent)
{
  setObjectName("replayRcPanel");
  setAttribute(Qt::WA_StyledBackground);
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(6, 5, 6, 6);
  layout->setSpacing(4);
  auto* title = new QLabel("RC INPUTS", this);
  title->setObjectName("replayRcTitle");
  layout->addWidget(title);
  _scroll = new QScrollArea(this);
  _scroll->setObjectName("replayRcScroll");
  _scroll->setWidgetResizable(true);
  _scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto* gridHost = new QWidget;
  gridHost->setObjectName("replayRcGrid");
  _grid = new QGridLayout(gridHost);
  _grid->setContentsMargins(0, 0, 0, 0);
  _grid->setSpacing(kRcCardGap);
  _grid->setAlignment(Qt::AlignTop);
  _scroll->setWidget(gridHost);
  layout->addWidget(_scroll);
}

void ULogReplayRcPanel::setControls(const std::vector<ULogReplayRcControl>& controls)
{
  for (auto* card : _cards)
  {
    delete card;
  }
  _cards.clear();
  _values.clear();
  _controls = controls;
  for (const auto& control : _controls)
  {
    auto* card = new QLabel(_scroll->widget());
    card->setAlignment(Qt::AlignCenter);
    card->setFixedHeight(kRcCardHeight);
    card->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    QFont font = card->font();
    font.setPixelSize(12);
    card->setFont(font);
    card->setTextFormat(Qt::RichText);
    card->setToolTip(QString("<qt>%1</qt>").arg((control.parameter.isEmpty() ? control.name
                                                                           : control.parameter).toHtmlEscaped()));
    _cards.push_back(card);
  }
  _columns = 0;
  positionCards();
}

void ULogReplayRcPanel::setValues(std::vector<ULogReplayRcValue> values)
{
  using Kind = ULogReplayRcControl::Kind;
  for (size_t i = 0; i < values.size(); ++i)
  {
    const auto& value = values[i];
    const bool initial = i >= _values.size();
    if (!initial && value == _values[i])
    {
      continue;
    }
    const auto& control = _controls[i];
    QLabel* card = _cards[i];
    QString state;
    bool active = false;
    if (value.position >= 0)
    {
      switch (control.kind)
      {
        case Kind::Switch:
          active = value.position == 1;
          state = active ? "ON" : "OFF";
          break;
        case Kind::Function:
          active = value.position == 1;
          state = active ? "PRESSED" : "RELEASED";
          break;
        case Kind::ThreePosition:
          state = value.position == 2 ? "HIGH" : (value.position == 1 ? "MID" : "LOW");
          break;
        case Kind::FlightMode:
          state = QString("SLOT %1").arg(value.position);
          break;
        case Kind::Pulse:
          break;
      }
    }
    const QString pwm = value.pwm < 0 ? QStringLiteral("—") :
      (value.estimatedPwm ? QString("~%1").arg(value.pwm) : QString::number(value.pwm));
    QString text = QString("<b>%1</b><br><small>CH%2 · %3</small>").arg(control.name.toHtmlEscaped())
                     .arg(control.channel).arg(pwm);
    if (!state.isEmpty())
    {
      text += QString("<br><small>%1</small>").arg(state);
    }
    if (initial || value.position != _values[i].position || (value.pwm < 0) != (_values[i].pwm < 0))
    {
      if (active)
      {
        card->setStyleSheet("background: #22483f; border: 1px solid #79f0c9; border-radius: 5px; color: #b8ffe8;");
      }
      else if (value.pwm >= 0)
      {
        card->setStyleSheet("background: #17282e; border: 1px solid #39565d; border-radius: 5px; color: #e6f2f3;");
      }
      else
      {
        card->setStyleSheet("background: #17282e; border: 1px solid #39565d; border-radius: 5px; color: #9ab0b3;");
      }
    }
    card->setText(text);
  }
  _values = std::move(values);
}

int ULogReplayRcPanel::preferredHeight(int width) const
{
  const int columns = rcColumns(width);
  const int rows = (static_cast<int>(_cards.size()) + columns - 1) / columns;
  return fontMetrics().height() + 17 + rows * (kRcCardHeight + kRcCardGap);
}

void ULogReplayRcPanel::resizeEvent(QResizeEvent* event)
{
  QWidget::resizeEvent(event);
  positionCards();
}

void ULogReplayRcPanel::positionCards()
{
  const int columns = rcColumns(width());
  if (columns == _columns)
  {
    return;
  }
  for (QLabel* card : _cards)
  {
    _grid->removeWidget(card);
  }
  for (int column = 0; column < 3; ++column)
  {
    _grid->setColumnStretch(column, column < columns ? 1 : 0);
  }
  for (int i = 0; i < static_cast<int>(_cards.size()); ++i)
  {
    _grid->addWidget(_cards[i], i / columns, i % columns);
  }
  _columns = columns;
}

ULogStickWidget::ULogStickWidget(const QString& title, bool verticalSelfCentring, QWidget* parent)
  : QWidget(parent), _title(title), _verticalSelfCentring(verticalSelfCentring)
{
  setAttribute(Qt::WA_TransparentForMouseEvents);
}

void ULogStickWidget::setValues(double horizontal, double vertical, bool valid)
{
  _h = std::max(-1.0, std::min(1.0, horizontal));
  _v = std::max(-1.0, std::min(1.0, vertical));
  _valid = valid;
  update();
}

void ULogStickWidget::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);

  const QRectF panel = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
  drawPanel(painter, panel);

  const double labelHeight = 16.0;
  QRectF gate = panel.adjusted(8, 8, -8, -(labelHeight + 6));
  // Keep the gate square so a stick deflection reads the same on both
  // axes however the panel is sized.
  const double side = std::min(gate.width(), gate.height());
  gate = QRectF(gate.center().x() - side / 2.0, gate.center().y() - side / 2.0, side, side);

  painter.setPen(QPen(QColor(0xff, 0xff, 0xff, 60), 1.0));
  painter.setBrush(QColor(0x0f, 0x11, 0x16, 180));
  painter.drawRoundedRect(gate, 4, 4);

  painter.setPen(QPen(QColor(0xff, 0xff, 0xff, 45), 1.0, Qt::DashLine));
  painter.drawLine(QPointF(gate.center().x(), gate.top()), QPointF(gate.center().x(), gate.bottom()));
  if (_verticalSelfCentring)
  {
    painter.drawLine(QPointF(gate.left(), gate.center().y()), QPointF(gate.right(), gate.center().y()));
  }

  if (_valid)
  {
    const QPointF pos(gate.center().x() + _h * gate.width() / 2.0 * 0.9,
                      gate.center().y() - _v * gate.height() / 2.0 * 0.9);
    // Cross-hairs to the gate edges make small deflections visible.
    painter.setPen(QPen(QColor(121, 240, 201, 90), 1.0));
    painter.drawLine(QPointF(gate.left(), pos.y()), QPointF(gate.right(), pos.y()));
    painter.drawLine(QPointF(pos.x(), gate.top()), QPointF(pos.x(), gate.bottom()));
    painter.setPen(QPen(QColor(0x20, 0x20, 0x20), 1.2));
    painter.setBrush(kAccent);
    painter.drawEllipse(pos, 5.0, 5.0);
  }

  painter.setPen(QColor(_valid ? 0xe6 : 0x88, _valid ? 0xe9 : 0x88, _valid ? 0xef : 0x88));
  setTextStyle(painter, 10);
  painter.drawText(QRectF(panel.left(), panel.bottom() - labelHeight - 2, panel.width(), labelHeight),
                    Qt::AlignCenter, painter.fontMetrics().elidedText(_valid ? _title : (_title + " (n/a)"),
                                                      Qt::ElideRight, width() - 6));
}
