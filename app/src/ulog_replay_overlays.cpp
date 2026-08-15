#include "ulog_replay_overlays.h"

#include "math_constants.h"

#include <QPainter>
#include <QLinearGradient>
#include <QPainterPath>
#include <QPolygonF>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace
{
constexpr double kDegToRad = 0.017453292519943295;

using Vec3 = std::array<double, 3>;

Vec3 operator-(const Vec3& a, const Vec3& b)
{
  return { a[0] - b[0], a[1] - b[1], a[2] - b[2] };
}

double dot(const Vec3& a, const Vec3& b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

Vec3 cross(const Vec3& a, const Vec3& b)
{
  return { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
}

Vec3 normalized(const Vec3& v)
{
  const double n = std::sqrt(dot(v, v));
  return n > 0.0 ? Vec3{ v[0] / n, v[1] / n, v[2] / n } : v;
}

// Body (x forward, y right, z down) -> world NED, for the usual
// aerospace Z-Y-X Euler sequence.
Vec3 bodyToWorld(const Vec3& p, double rollRad, double pitchRad, double yawRad)
{
  const double cr = std::cos(rollRad), sr = std::sin(rollRad);
  const double cp = std::cos(pitchRad), sp = std::sin(pitchRad);
  const double cy = std::cos(yawRad), sy = std::sin(yawRad);

  // Rx
  const Vec3 a{ p[0], cr * p[1] - sr * p[2], sr * p[1] + cr * p[2] };
  // Ry
  const Vec3 b{ cp * a[0] + sp * a[2], a[1], -sp * a[0] + cp * a[2] };
  // Rz
  return { cy * b[0] - sy * b[1], sy * b[0] + cy * b[1], b[2] };
}

// Fixed chase camera: behind (-x) and above (-z, NED) the origin.
struct Camera
{
  Vec3 eye{ -4.2, 0.0, -2.4 };
  Vec3 forward;
  Vec3 right;
  Vec3 up;
  QPointF centre;
  double focal = 1.0;

  Camera(const QRectF& viewport)
  {
    const Vec3 target{ 0.0, 0.0, 0.0 };
    forward = normalized(target - eye);
    const Vec3 worldUp{ 0.0, 0.0, -1.0 };  // NED: up is -z
    right = normalized(cross(forward, worldUp));
    up = cross(right, forward);
    centre = viewport.center();
    focal = std::min(viewport.width(), viewport.height()) * 1.7;
  }

  QPointF project(const Vec3& world, double* depth) const
  {
    const Vec3 d = world - eye;
    const double z = std::max(0.1, dot(d, forward));
    *depth = z;
    return QPointF(centre.x() + focal * dot(d, right) / z, centre.y() - focal * dot(d, up) / z);
  }
};

// One projected piece of the model, kept with its depth so the pieces can
// be painted far-to-near (a painter's-algorithm stand-in for a z-buffer).
struct Facet
{
  QPolygonF polygon;
  QColor fill;
  QColor outline;
  double depth = 0.0;
  double penWidth = 0.0;  // > 0 draws a line instead of a filled shape
};

// Quadcopter in body units: 4 arms out to the motors, a body plate and a
// nose marker. Front arms are drawn in a warm colour, the usual
// orientation cue on a real airframe.
void buildModel(const Camera& camera, double rollRad, double pitchRad, double yawRad, std::vector<Facet>* out)
{
  constexpr double kArm = 0.72;      // motor offset along both body axes
  constexpr double kRotor = 0.44;    // rotor disc radius
  constexpr double kDeck = -0.10;    // arms sit slightly above the CG (z down)

  const auto toScreen = [&](const Vec3& body, double* depth) {
    return camera.project(bodyToWorld(body, rollRad, pitchRad, yawRad), depth);
  };

  struct Motor
  {
    double x;
    double y;
    bool front;
  };
  const Motor motors[] = {
    { kArm, kArm, true }, { kArm, -kArm, true }, { -kArm, -kArm, false }, { -kArm, kArm, false },
  };

  // Arms.
  double centreDepth = 0.0;
  const QPointF centre = toScreen({ 0.0, 0.0, kDeck }, &centreDepth);
  for (const Motor& m : motors)
  {
    double depth = 0.0;
    const QPointF tip = toScreen({ m.x, m.y, kDeck }, &depth);
    Facet arm;
    arm.polygon << centre << tip;
    arm.outline = m.front ? QColor(0xff, 0x8a, 0x3d) : QColor(0xc8, 0xcc, 0xd4);
    arm.depth = (depth + centreDepth) / 2.0;
    arm.penWidth = 4.0;
    out->push_back(arm);
  }

  // Body plate.
  {
    Facet body;
    double depthSum = 0.0;
    const Vec3 corners[] = { { 0.34, -0.26, kDeck },
                             { 0.34, 0.26, kDeck },
                             { -0.34, 0.26, kDeck },
                             { -0.34, -0.26, kDeck } };
    for (const Vec3& c : corners)
    {
      double depth = 0.0;
      body.polygon << toScreen(c, &depth);
      depthSum += depth;
    }
    body.fill = QColor(0x33, 0x3a, 0x46, 230);
    body.outline = QColor(0xe6, 0xe9, 0xef);
    body.depth = depthSum / 4.0;
    out->push_back(body);
  }

  // Nose arrow, so heading stays readable even when the model is small.
  {
    Facet nose;
    double depthSum = 0.0;
    const Vec3 corners[] = { { 0.92, 0.0, kDeck }, { 0.36, -0.16, kDeck }, { 0.36, 0.16, kDeck } };
    for (const Vec3& c : corners)
    {
      double depth = 0.0;
      nose.polygon << toScreen(c, &depth);
      depthSum += depth;
    }
    nose.fill = QColor(0xff, 0x8a, 0x3d);
    nose.outline = QColor(0x20, 0x20, 0x20);
    nose.depth = depthSum / 3.0;
    out->push_back(nose);
  }

  // Rotor discs, sampled as polygons because a rotated circle projects to
  // an ellipse that QPainter cannot draw directly.
  for (const Motor& m : motors)
  {
    Facet disc;
    double depthSum = 0.0;
    constexpr int kSegments = 20;
    for (int i = 0; i < kSegments; ++i)
    {
      const double a = 2.0 * PI * i / kSegments;
      double depth = 0.0;
      disc.polygon << toScreen({ m.x + kRotor * std::cos(a), m.y + kRotor * std::sin(a), kDeck - 0.06 }, &depth);
      depthSum += depth;
    }
    disc.fill = m.front ? QColor(0xff, 0x8a, 0x3d, 70) : QColor(0xc8, 0xcc, 0xd4, 60);
    disc.outline = m.front ? QColor(0xff, 0x8a, 0x3d, 200) : QColor(0xc8, 0xcc, 0xd4, 180);
    disc.depth = depthSum / kSegments;
    out->push_back(disc);
  }
}

void drawPanel(QPainter& painter, const QRectF& rect)
{
  QPainterPath path;
  path.addRoundedRect(rect, 8, 8);
  painter.fillPath(path, QColor(0x1c, 0x1f, 0x26, 205));
  painter.setPen(QPen(QColor(0xff, 0xff, 0xff, 40), 1.0));
  painter.drawPath(path);
}
}  // namespace

ULogAttitudeWidget::ULogAttitudeWidget(QWidget* parent) : QWidget(parent)
{
  setAttribute(Qt::WA_TransparentForMouseEvents);
  setMinimumSize(180, 160);
}

void ULogAttitudeWidget::setAttitude(double rollDeg, double pitchDeg, double yawDeg, bool valid)
{
  _roll = rollDeg;
  _pitch = pitchDeg;
  _yaw = yawDeg;
  _valid = valid;
  update();
}

void ULogAttitudeWidget::setReadouts(double altMeters, double groundSpeed)
{
  _alt = altMeters;
  _speed = groundSpeed;
  update();
}

void ULogAttitudeWidget::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);

  const QRectF panel = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
  drawPanel(painter, panel);

  const QRectF scene = panel.adjusted(6, 6, -6, -26);
  painter.save();
  QPainterPath clip;
  clip.addRoundedRect(scene, 6, 6);
  painter.setClipPath(clip);

  const Camera camera(scene);

  // Ground plane under the model, drawn in the same projection. With the
  // camera fixed in the world frame this is what makes a bank or a pitch
  // read as an attitude rather than as a spinning picture - an
  // instrument-style horizon would rotate against the model instead.
  {
    QLinearGradient sky(scene.topLeft(), scene.bottomLeft());
    sky.setColorAt(0.0, QColor(0x14, 0x1b, 0x28));
    sky.setColorAt(1.0, QColor(0x23, 0x2a, 0x36));
    painter.fillRect(scene, sky);

    painter.setPen(QPen(QColor(0x7f, 0x8c, 0xa3, 90), 1.0));
    const auto groundPoint = [&](double x, double y) {
      double depth = 0.0;
      return camera.project({ x, y, 0.0 }, &depth);
    };
    // Kept in front of the camera (which sits at x = -4.2) so nothing has
    // to be clipped against the image plane.
    for (int i = -5; i <= 5; ++i)
    {
      painter.drawLine(groundPoint(-3.0, i), groundPoint(6.0, i));
    }
    for (int i = -3; i <= 6; ++i)
    {
      painter.drawLine(groundPoint(i, -5.0), groundPoint(i, 5.0));
    }
  }

  if (_valid)
  {
    std::vector<Facet> facets;
    buildModel(camera, _roll * kDegToRad, _pitch * kDegToRad, _yaw * kDegToRad, &facets);
    std::sort(facets.begin(), facets.end(), [](const Facet& a, const Facet& b) { return a.depth > b.depth; });

    for (const Facet& facet : facets)
    {
      if (facet.penWidth > 0.0)
      {
        painter.setPen(QPen(facet.outline, facet.penWidth, Qt::SolidLine, Qt::RoundCap));
        painter.drawPolyline(facet.polygon);
        continue;
      }
      painter.setPen(QPen(facet.outline, 1.2));
      painter.setBrush(facet.fill);
      painter.drawPolygon(facet.polygon);
    }
  }
  else
  {
    painter.setPen(QColor(0xc8, 0xcc, 0xd4));
    painter.drawText(scene, Qt::AlignCenter, "No attitude in this log");
  }
  painter.restore();

  // Readouts.
  painter.setPen(QColor(0xe6, 0xe9, 0xef));
  QFont font = painter.font();
  font.setPointSizeF(std::max(7.5, font.pointSizeF() - 1.0));
  painter.setFont(font);

  const QRectF textRow(panel.left() + 8, panel.bottom() - 22, panel.width() - 16, 18);
  if (_valid)
  {
    painter.drawText(textRow, Qt::AlignLeft | Qt::AlignVCenter,
                      QString("R %1  P %2  Y %3")
                          .arg(_roll, 0, 'f', 1)
                          .arg(_pitch, 0, 'f', 1)
                          .arg(_yaw < 0.0 ? _yaw + 360.0 : _yaw, 0, 'f', 1));
  }
  if (!std::isnan(_alt))
  {
    painter.drawText(textRow, Qt::AlignRight | Qt::AlignVCenter, QString("%1 m").arg(_alt, 0, 'f', 1));
  }
  if (!std::isnan(_speed) && _speed > 0.0)
  {
    painter.drawText(QRectF(panel.left() + 8, panel.top() + 4, panel.width() - 16, 16),
                      Qt::AlignRight | Qt::AlignVCenter, QString("%1 m/s").arg(_speed, 0, 'f', 1));
  }
}

ULogStickWidget::ULogStickWidget(const QString& title, bool verticalSelfCentring, QWidget* parent)
  : QWidget(parent), _title(title), _verticalSelfCentring(verticalSelfCentring)
{
  setAttribute(Qt::WA_TransparentForMouseEvents);
  setMinimumSize(90, 104);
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
    painter.setPen(QPen(QColor(0xff, 0x8a, 0x3d, 90), 1.0));
    painter.drawLine(QPointF(gate.left(), pos.y()), QPointF(gate.right(), pos.y()));
    painter.drawLine(QPointF(pos.x(), gate.top()), QPointF(pos.x(), gate.bottom()));
    painter.setPen(QPen(QColor(0x20, 0x20, 0x20), 1.2));
    painter.setBrush(QColor(0xff, 0x8a, 0x3d));
    painter.drawEllipse(pos, 5.0, 5.0);
  }

  painter.setPen(QColor(_valid ? 0xe6 : 0x88, _valid ? 0xe9 : 0x88, _valid ? 0xef : 0x88));
  QFont font = painter.font();
  font.setPointSizeF(std::max(7.0, font.pointSizeF() - 1.5));
  painter.setFont(font);
  painter.drawText(QRectF(panel.left(), panel.bottom() - labelHeight - 2, panel.width(), labelHeight),
                    Qt::AlignCenter, _valid ? _title : (_title + " (n/a)"));
}
