#include "attitude_indicator.h"

#include <QMouseEvent>

#include "screen_scaling.h"

#include <QFont>
#include <QPainter>
#include <QtMath>
#include <cmath>

namespace
{
constexpr int kSize = 72;
constexpr int kHeadingTextHeight = 16;
constexpr double kPi = 3.14159265358979323846;
}  // namespace

AttitudeIndicator::AttitudeIndicator(MavlinkReceiver* receiver, QWidget* parent)
    : QWidget(parent), _receiver(receiver), _size(ScreenScaling::scaled(kSize)),
      _headingTextHeight(ScreenScaling::scaled(kHeadingTextHeight))
{
  // Fixed, but sized for the screen: the indicator is a fixed-aspect icon,
  // so it shrinks with the rest of the layout rather than stretching.
  setFixedSize(_size, _size + _headingTextHeight);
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

  const QRectF bounds(1, 1, _size - 2, _size - 2);
  const QPointF center = bounds.center();
  const double radius = bounds.width() / 2.0;
  const QRectF headingTextRect(0, _size, width(), _headingTextHeight);

  if (!_receiver->hasAttitude())
  {
    painter.setPen(QPen(Qt::black, 1));
    painter.setBrush(QColor(0x80, 0x80, 0x80));
    painter.drawEllipse(bounds);
    painter.setPen(Qt::white);
    painter.drawText(bounds, Qt::AlignCenter, "N/A");
    painter.setPen(Qt::black);
    painter.drawText(headingTextRect, Qt::AlignCenter, "HDG --");
    return;
  }

  painter.save();
  painter.setClipRegion(QRegion(bounds.toRect(), QRegion::Ellipse));

  painter.translate(center);
  painter.rotate(-qRadiansToDegrees(_receiver->roll()));

  // Pitch shifts the horizon vertically; scaled so +-90deg pitch spans the
  // full visible diameter.
  const double pitchPixelsPerRadian = (2.0 * radius) / kPi;
  const double horizonY = _receiver->pitch() * pitchPixelsPerRadian;

  const double big = radius * 3;  // oversize so rotation never reveals a gap
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(0x4a, 0x90, 0xd9));  // sky
  painter.drawRect(QRectF(-big, -big, 2 * big, big + horizonY));
  painter.setBrush(QColor(0x8b, 0x5a, 0x2b));  // ground
  painter.drawRect(QRectF(-big, horizonY, 2 * big, big));

  painter.setPen(QPen(Qt::white, 2));
  painter.drawLine(QPointF(-big, horizonY), QPointF(big, horizonY));

  painter.restore();

  // Fixed aircraft symbol (doesn't rotate with roll/pitch) and outer ring.
  painter.setPen(QPen(Qt::black, 1));
  painter.setBrush(Qt::NoBrush);
  painter.drawEllipse(bounds);

  painter.setPen(QPen(Qt::yellow, 2));
  painter.drawLine(QPointF(center.x() - radius * 0.5, center.y()), QPointF(center.x() - radius * 0.15, center.y()));
  painter.drawLine(QPointF(center.x() + radius * 0.15, center.y()), QPointF(center.x() + radius * 0.5, center.y()));
  painter.setBrush(Qt::yellow);
  painter.drawEllipse(center, 2.0, 2.0);

  // Heading: an "N" marker on the ring at the current bearing of true north
  // relative to the nose (like a mini compass rose - as the vehicle yaws
  // right, north appears to swing left around the ring), plus a numeric
  // readout below for precision.
  const double yawDeg = qRadiansToDegrees(_receiver->yaw());
  painter.save();
  painter.translate(center);
  painter.rotate(-yawDeg);
  painter.translate(0, -radius + 8);
  painter.rotate(yawDeg);  // keep the letter itself upright
  painter.setPen(Qt::red);
  QFont font = painter.font();
  font.setBold(true);
  painter.setFont(font);
  painter.drawText(QRectF(-8, -8, 16, 16), Qt::AlignCenter, "N");
  painter.restore();

  int headingDeg = static_cast<int>(std::lround(yawDeg));
  headingDeg = ((headingDeg % 360) + 360) % 360;
  painter.setPen(Qt::black);
  painter.drawText(headingTextRect, Qt::AlignCenter, QString("HDG %1°").arg(headingDeg));
}

void AttitudeIndicator::mousePressEvent(QMouseEvent* event)
{
  emit clicked();
  QWidget::mousePressEvent(event);
}
