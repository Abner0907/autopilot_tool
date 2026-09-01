#include "mission_patterns.h"

#include <QPointF>

#include <algorithm>
#include <cmath>

namespace missionpattern
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

// A local east-north plane about the area's centroid, in metres. Every
// pattern here is a few hundred metres across at most, where a tangent
// plane is exact to well under the precision anyone flies to.
struct LocalFrame
{
  double lat0 = 0.0;
  double lon0 = 0.0;
  double metresPerDegLat = 111132.0;
  double metresPerDegLon = 111320.0;
};

LocalFrame frameFor(const QVector<GeoPoint>& polygon)
{
  LocalFrame frame;
  double latSum = 0.0;
  double lonSum = 0.0;
  for (const GeoPoint& point : polygon)
  {
    latSum += point.lat;
    lonSum += point.lon;
  }
  frame.lat0 = latSum / polygon.size();
  frame.lon0 = lonSum / polygon.size();

  const double p = frame.lat0 * kPi / 180.0;
  frame.metresPerDegLat = 111132.92 - 559.82 * std::cos(2 * p) + 1.175 * std::cos(4 * p) - 0.0023 * std::cos(6 * p);
  frame.metresPerDegLon = 111412.84 * std::cos(p) - 93.5 * std::cos(3 * p) + 0.118 * std::cos(5 * p);
  return frame;
}

QPointF toLocal(const LocalFrame& frame, const GeoPoint& point)
{
  return QPointF((point.lon - frame.lon0) * frame.metresPerDegLon, (point.lat - frame.lat0) * frame.metresPerDegLat);
}

GeoPoint toGeo(const LocalFrame& frame, const QPointF& local)
{
  GeoPoint point;
  point.lat = frame.lat0 + local.y() / frame.metresPerDegLat;
  point.lon = frame.lon0 + local.x() / frame.metresPerDegLon;
  return point;
}

QPointF rotate(const QPointF& point, double radians)
{
  const double c = std::cos(radians);
  const double s = std::sin(radians);
  return QPointF(point.x() * c - point.y() * s, point.x() * s + point.y() * c);
}

MissionItem waypoint(const GeoPoint& position, double altitude, double holdSeconds, float yaw)
{
  MissionItem item;
  item.command = MAV_CMD_NAV_WAYPOINT;
  item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
  item.latitude = position.lat;
  item.longitude = position.lon;
  item.altitude = altitude;
  item.param1 = static_cast<float>(holdSeconds);
  item.param4 = yaw;
  return item;
}

// Where a horizontal line at `y` crosses the polygon's edges. Sorted, so
// consecutive pairs are the spans inside it - which is what makes a
// concave area work as well as a convex one.
QVector<double> crossings(const QVector<QPointF>& polygon, double y)
{
  QVector<double> xs;
  for (int i = 0; i < polygon.size(); ++i)
  {
    const QPointF& a = polygon[i];
    const QPointF& b = polygon[(i + 1) % polygon.size()];
    // Half-open test, so a vertex exactly on the line is counted once
    // rather than opening and closing a span of zero width.
    if ((a.y() <= y && b.y() > y) || (b.y() <= y && a.y() > y))
    {
      const double t = (y - a.y()) / (b.y() - a.y());
      xs.append(a.x() + t * (b.x() - a.x()));
    }
  }
  std::sort(xs.begin(), xs.end());
  return xs;
}
}  // namespace

QVector<MissionItem> survey(const QVector<GeoPoint>& polygon, const SurveyParams& params, QString* error)
{
  const auto fail = [error](const QString& message) {
    if (error)
    {
      *error = message;
    }
    return QVector<MissionItem>();
  };

  if (polygon.size() < 3)
  {
    return fail("A survey needs an area of at least three corners.");
  }
  if (params.lineSpacing <= 0.1)
  {
    return fail("The line spacing has to be more than 0.1 m.");
  }

  const LocalFrame frame = frameFor(polygon);
  const double angle = params.gridAngleDeg * kPi / 180.0;

  // Rotate the area so the transects run along x; the lines are then
  // horizontal and clipping is a scanline.
  QVector<QPointF> rotated;
  rotated.reserve(polygon.size());
  for (const GeoPoint& point : polygon)
  {
    rotated.append(rotate(toLocal(frame, point), -angle));
  }

  double minY = rotated.first().y();
  double maxY = minY;
  for (const QPointF& point : rotated)
  {
    minY = std::min(minY, point.y());
    maxY = std::max(maxY, point.y());
  }

  // Half a spacing in from the edge: a line exactly on the boundary
  // photographs half a swath of nothing.
  QVector<MissionItem> items;
  bool reverse = false;
  const int maxLines = 2000;  // a spacing typo should not build a million waypoints
  int lineCount = 0;
  for (double y = minY + params.lineSpacing / 2.0; y <= maxY; y += params.lineSpacing)
  {
    if (++lineCount > maxLines)
    {
      return fail("That spacing needs more than 2000 lines - check the area and the spacing.");
    }
    const QVector<double> xs = crossings(rotated, y);
    for (int i = 0; i + 1 < xs.size(); i += 2)
    {
      double x0 = xs[i] - params.turnaroundDistance;
      double x1 = xs[i + 1] + params.turnaroundDistance;
      if (reverse)
      {
        std::swap(x0, x1);
      }
      items.append(waypoint(toGeo(frame, rotate(QPointF(x0, y), angle)), params.altitude, params.holdSeconds, NAN));
      items.append(waypoint(toGeo(frame, rotate(QPointF(x1, y), angle)), params.altitude, params.holdSeconds, NAN));
    }
    reverse = !reverse;
  }

  if (items.isEmpty())
  {
    return fail("No survey lines fit in that area at that spacing.");
  }
  if (error)
  {
    error->clear();
  }
  return items;
}

QVector<MissionItem> structureScan(const QVector<GeoPoint>& polygon, const StructureScanParams& params,
                                   QString* error)
{
  const auto fail = [error](const QString& message) {
    if (error)
    {
      *error = message;
    }
    return QVector<MissionItem>();
  };

  if (polygon.size() < 3)
  {
    return fail("A structure scan needs a footprint of at least three corners.");
  }
  if (params.layers < 1)
  {
    return fail("A structure scan needs at least one layer.");
  }

  const LocalFrame frame = frameFor(polygon);
  QVector<QPointF> local;
  local.reserve(polygon.size());
  for (const GeoPoint& point : polygon)
  {
    local.append(toLocal(frame, point));
  }

  // Signed area decides the winding, which decides which way "outwards"
  // is - offsetting the wrong way would fly the loop through the
  // structure.
  double twiceArea = 0.0;
  for (int i = 0; i < local.size(); ++i)
  {
    const QPointF& a = local[i];
    const QPointF& b = local[(i + 1) % local.size()];
    twiceArea += a.x() * b.y() - b.x() * a.y();
  }
  const double winding = (twiceArea >= 0.0) ? 1.0 : -1.0;

  // Offset each corner along its angle bisector, by the distance that
  // puts both adjacent edges exactly scanDistance out. Exact for a convex
  // footprint, which is what a building or a tower is.
  QVector<QPointF> offset;
  offset.reserve(local.size());
  for (int i = 0; i < local.size(); ++i)
  {
    const QPointF& previous = local[(i + local.size() - 1) % local.size()];
    const QPointF& current = local[i];
    const QPointF& next = local[(i + 1) % local.size()];

    const QPointF in = current - previous;
    const QPointF out = next - current;
    const double inLength = std::hypot(in.x(), in.y());
    const double outLength = std::hypot(out.x(), out.y());
    if (inLength < 1e-6 || outLength < 1e-6)
    {
      continue;  // a repeated corner has no direction to offset along
    }

    // Outward normal of each edge, for this winding.
    const QPointF inNormal(winding * in.y() / inLength, -winding * in.x() / inLength);
    const QPointF outNormal(winding * out.y() / outLength, -winding * out.x() / outLength);
    QPointF bisector = inNormal + outNormal;
    const double bisectorLength = std::hypot(bisector.x(), bisector.y());
    if (bisectorLength < 1e-6)
    {
      // A spike: the two edges fold back on each other, so there is no
      // bisector - use one edge's normal rather than dividing by nothing.
      bisector = outNormal;
      offset.append(current + bisector * params.scanDistance);
      continue;
    }
    bisector /= bisectorLength;
    // cos of half the corner angle; the offset along the bisector has to
    // grow at a sharp corner to keep both edges the right distance out.
    const double cosHalf = std::max(0.2, (bisector.x() * outNormal.x() + bisector.y() * outNormal.y()));
    offset.append(current + bisector * (params.scanDistance / cosHalf));
  }
  if (offset.size() < 3)
  {
    return fail("That footprint has too few distinct corners.");
  }

  // Centre of the structure, for the yaw that keeps the camera on it.
  QPointF centre(0, 0);
  for (const QPointF& point : local)
  {
    centre += point;
  }
  centre /= static_cast<double>(local.size());

  QVector<MissionItem> items;
  for (int layer = 0; layer < params.layers; ++layer)
  {
    const int index = params.startFromTop ? (params.layers - 1 - layer) : layer;
    const double altitude = params.bottomAltitude + index * params.layerHeight;

    for (int i = 0; i < offset.size(); ++i)
    {
      float yaw = NAN;
      if (params.pointAtStructure)
      {
        // Compass bearing from the waypoint to the structure's centre.
        const QPointF toCentre = centre - offset[i];
        const double bearing = std::atan2(toCentre.x(), toCentre.y()) * 180.0 / kPi;
        yaw = static_cast<float>(bearing < 0.0 ? bearing + 360.0 : bearing);
      }
      items.append(waypoint(toGeo(frame, offset[i]), altitude, 0.0, yaw));
    }
    // Close the loop, so a layer is flown all the way round before the
    // next one starts.
    if (!offset.isEmpty())
    {
      float yaw = NAN;
      if (params.pointAtStructure)
      {
        const QPointF toCentre = centre - offset.first();
        const double bearing = std::atan2(toCentre.x(), toCentre.y()) * 180.0 / kPi;
        yaw = static_cast<float>(bearing < 0.0 ? bearing + 360.0 : bearing);
      }
      items.append(waypoint(toGeo(frame, offset.first()), altitude, 0.0, yaw));
    }
  }

  if (error)
  {
    error->clear();
  }
  return items;
}

}  // namespace missionpattern
