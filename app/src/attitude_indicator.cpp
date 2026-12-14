#include "attitude_indicator.h"

#include <QMouseEvent>

#include "screen_scaling.h"

#include <QFont>
#include <QLinearGradient>
#include <QPainter>
#include <QtMath>
#include <cmath>

namespace
{
constexpr int kDialSize = 90;
constexpr int kReadoutWidth = 132;
constexpr int kGap = 14;
constexpr double kPi = 3.14159265358979323846;
}  // namespace

AttitudeIndicator::AttitudeIndicator(MavlinkReceiver* receiver, QWidget* parent)
    : QWidget(parent), _receiver(receiver), _size(ScreenScaling::scaled(kDialSize)),
      _headingTextHeight(ScreenScaling::scaled(kReadoutWidth))
{
  setFixedSize(_size + ScreenScaling::scaled(kGap) + _headingTextHeight, _size);
  connect(_receiver, &MavlinkReceiver::attitudeUpdated, this, &AttitudeIndicator::onAttitudeUpdated);
}

void AttitudeIndicator::onAttitudeUpdated()
{
  update();
}

void AttitudeIndicator::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);

  const QRectF outerBounds(1, 1, _size - 2, _size - 2);
  const QPointF center = outerBounds.center();
  const double outerR = outerBounds.width() / 2.0;
  const double innerR = outerR * 0.68;
  const QRectF innerBounds(center.x() - innerR, center.y() - innerR, innerR * 2.0, innerR * 2.0);

  // Outer light bezel ring (matches Figma Attitude gauge)
  painter.setPen(QPen(QColor(0xdc, 0xe1, 0xee), 1.5));
  painter.setBrush(QColor(0xf4, 0xf6, 0xfb));
  painter.drawEllipse(outerBounds);

  const bool hasAtt = _receiver->hasAttitude();
  const double yawDeg = hasAtt ? qRadiansToDegrees(_receiver->yaw()) : 0.0;
  const double rollDeg = hasAtt ? qRadiansToDegrees(_receiver->roll()) : 0.0;
  const double pitchDeg = hasAtt ? qRadiansToDegrees(_receiver->pitch()) : 0.0;

  // Rotating compass ticks & cardinal letters (N/E/S/W)
  painter.save();
  painter.translate(center);
  painter.rotate(-yawDeg);
  painter.setPen(QPen(QColor(0x94, 0xa3, 0xb8), 1.0));
  for (int deg = 0; deg < 360; deg += 15)
  {
    const double rad = qDegreesToRadians(static_cast<double>(deg));
    const bool major = (deg % 90 == 0);
    const double r1 = outerR - 2.5;
    const double r2 = major ? (outerR - 6.5) : (outerR - 4.5);
    painter.drawLine(QPointF(r1 * std::sin(rad), -r1 * std::cos(rad)),
                     QPointF(r2 * std::sin(rad), -r2 * std::cos(rad)));
  }
  QFont cardinalFont = painter.font();
  cardinalFont.setPointSizeF(7.0);
  cardinalFont.setBold(true);
  painter.setFont(cardinalFont);
  struct Cardinal
  {
    const char* text;
    double angle;
    QColor color;
  };
  const Cardinal cardinals[] = {
    { "N", 0.0, QColor(0xe5, 0x18, 0x37) },
    { "E", 90.0, QColor(0x33, 0x41, 0x55) },
    { "S", 180.0, QColor(0x33, 0x41, 0x55) },
    { "W", 270.0, QColor(0x33, 0x41, 0x55) },
  };
  const double labelR = (outerR + innerR) / 2.0;
  for (const Cardinal& c : cardinals)
  {
    painter.save();
    painter.rotate(c.angle);
    painter.translate(0, -labelR);
    painter.rotate(yawDeg - c.angle);
    painter.setPen(c.color);
    painter.drawText(QRectF(-7, -7, 14, 14), Qt::AlignCenter, c.text);
    painter.restore();
  }
  painter.restore();

  // Inner artificial horizon
  if (!hasAtt)
  {
    painter.setPen(QPen(QColor(0xc8, 0xd1, 0xe0), 1.5));
    painter.setBrush(QColor(0xe5, 0xea, 0xf4));
    painter.drawEllipse(innerBounds);
    painter.setPen(QColor(0x6b, 0x72, 0x80));
    QFont f = painter.font();
    f.setBold(true);
    painter.setFont(f);
    painter.drawText(innerBounds, Qt::AlignCenter, "N/A");
  }
  else
  {
    painter.save();
    painter.setClipRegion(QRegion(innerBounds.toRect(), QRegion::Ellipse));
    painter.translate(center);
    painter.rotate(-rollDeg);

    const double pitchPixelsPerRadian = (2.0 * innerR) / kPi;
    const double horizonY = _receiver->pitch() * pitchPixelsPerRadian;
    const double big = innerR * 3.0;

    painter.setPen(Qt::NoPen);
    QLinearGradient sky(0, -innerR, 0, horizonY);
    sky.setColorAt(0.0, QColor(0x25, 0x63, 0xeb));
    sky.setColorAt(1.0, QColor(0x60, 0xa5, 0xfa));
    painter.setBrush(sky);
    painter.drawRect(QRectF(-big, -big, 2 * big, big + horizonY));

    QLinearGradient ground(0, horizonY, 0, innerR);
    ground.setColorAt(0.0, QColor(0xa6, 0x74, 0x43));
    ground.setColorAt(1.0, QColor(0x78, 0x4d, 0x24));
    painter.setBrush(ground);
    painter.drawRect(QRectF(-big, horizonY, 2 * big, big));

    painter.setPen(QPen(Qt::white, 1.8));
    painter.drawLine(QPointF(-big, horizonY), QPointF(big, horizonY));
    painter.restore();

    painter.setPen(QPen(QColor(0x94, 0xa3, 0xb8), 1.5));
    painter.setBrush(Qt::NoBrush);
    painter.drawEllipse(innerBounds);

    // Fixed aircraft symbol
    painter.setPen(QPen(QColor(0xfb, 0xbf, 0x24), 2.2, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(QPointF(center.x() - innerR * 0.48, center.y()), QPointF(center.x() - innerR * 0.14, center.y()));
    painter.drawLine(QPointF(center.x() + innerR * 0.14, center.y()), QPointF(center.x() + innerR * 0.48, center.y()));
    painter.setBrush(QColor(0xfb, 0xbf, 0x24));
    painter.setPen(Qt::NoPen);
    painter.drawEllipse(center, 2.2, 2.2);
  }

  // Right-side Figma readout: ATTITUDE caption, HDG pill, PITCH / ROLL text
  const int rx = _size + ScreenScaling::scaled(kGap);
  const int rw = width() - rx;

  QFont capFont = painter.font();
  capFont.setPointSizeF(8.0);
  capFont.setBold(true);
  painter.setFont(capFont);
  painter.setPen(QColor(0x7b, 0x84, 0x94));
  painter.drawText(QRect(rx, 10, rw, 16), Qt::AlignLeft | Qt::AlignVCenter, "ATTITUDE");

  int headingDeg = static_cast<int>(std::lround(yawDeg));
  headingDeg = ((headingDeg % 360) + 360) % 360;
  const QString hdgText =
      hasAtt ? QString("HDG %1°").arg(headingDeg, 3, 10, QLatin1Char('0')) : QString("HDG --");

  const QRect pillRect(rx, 31, qMin(rw - 4, 96), 24);
  painter.setPen(Qt::NoPen);
  painter.setBrush(hasAtt ? QColor(0xf2, 0xf7, 0xff) : QColor(0xf5, 0xf6, 0xfa));
  painter.drawRoundedRect(pillRect, 12, 12);

  QFont mono("monospace");
  mono.setStyleHint(QFont::TypeWriter);
  mono.setPointSizeF(9.5);
  mono.setBold(true);
  painter.setFont(mono);
  painter.setPen(hasAtt ? QColor(0x1b, 0x59, 0xf8) : QColor(0x4d, 0x4d, 0x4d));
  painter.drawText(pillRect, Qt::AlignCenter, hdgText);

  mono.setPointSizeF(8.0);
  mono.setBold(false);
  painter.setFont(mono);
  painter.setPen(QColor(0x6b, 0x72, 0x80));
  const QString prText = hasAtt
                             ? QString("P %1° · R %2°").arg(pitchDeg, 0, 'f', 1).arg(rollDeg, 0, 'f', 1)
                             : QString("NO ATTITUDE");
  painter.drawText(QRect(rx, 61, rw, 18), Qt::AlignLeft | Qt::AlignVCenter, prText);
}

void AttitudeIndicator::mousePressEvent(QMouseEvent* event)
{
  emit clicked();
  QWidget::mousePressEvent(event);
}
