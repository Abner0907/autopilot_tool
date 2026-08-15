#include "ulog_map_widget.h"

#include <QNetworkAccessManager>
#include <QNetworkRequest>
#include <QNetworkReply>
#include <QPainter>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QResizeEvent>
#include <QUrl>
#include <algorithm>
#include <cmath>

namespace
{
constexpr int kTileSize = 256;
constexpr int kMinZoom = 2;
constexpr int kMaxZoom = 21;
// Tiles are small; a few hundred is plenty to keep panning smooth while
// bounding memory.
constexpr int kMaxCachedTiles = 600;

constexpr double kPi = 3.14159265358979323846;
}  // namespace

ULogMapWidget::ULogMapWidget(QWidget* parent) : QWidget(parent)
{
  setMinimumSize(320, 240);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

  _network = new QNetworkAccessManager(this);
  connect(_network, &QNetworkAccessManager::finished, this, &ULogMapWidget::onTileFetched);
}

QString ULogMapWidget::mapSourceName(MapSource source)
{
  switch (source)
  {
    case GoogleHybrid: return "Google Hybrid";
    case GoogleNormal: return "Google Normal";
    case GoogleSatellite: return "Google Satellite";
    case AMapHybrid: return "AMap Hybrid";
    case AMapNormal: return "AMap Normal";
    case AMapSatellite: return "AMap Satellite";
  }
  return "Google Hybrid";
}

// Same tile endpoints mavftp_gui.py's map view uses.
QString ULogMapWidget::tileUrl(int x, int y, int zoom) const
{
  switch (_source)
  {
    case GoogleNormal:
      return QString("https://mt0.google.com/vt/lyrs=m&hl=en&x=%1&y=%2&z=%3&s=Ga").arg(x).arg(y).arg(zoom);
    case GoogleSatellite:
      return QString("https://mt0.google.com/vt/lyrs=s&hl=en&x=%1&y=%2&z=%3&s=Ga").arg(x).arg(y).arg(zoom);
    case GoogleHybrid:
      return QString("https://mt0.google.com/vt/lyrs=y&hl=en&x=%1&y=%2&z=%3&s=Ga").arg(x).arg(y).arg(zoom);
    case AMapNormal:
      return QString("https://webrd01.is.autonavi.com/appmaptile?lang=zh_cn&size=1&scale=1&style=7&x=%1&y=%2&z=%3")
          .arg(x)
          .arg(y)
          .arg(zoom);
    case AMapSatellite:
    case AMapHybrid:
      return QString("https://webst01.is.autonavi.com/appmaptile?style=6&x=%1&y=%2&z=%3").arg(x).arg(y).arg(zoom);
  }
  return QString();
}

bool ULogMapWidget::sourceUsesGcj02() const
{
  return _source == AMapNormal || _source == AMapSatellite || _source == AMapHybrid;
}

// Public WGS-84 -> GCJ-02 shift. Only applies inside (roughly) mainland
// China; elsewhere GCJ-02 is defined to equal WGS-84, so the track is left
// alone.
void ULogMapWidget::wgs84ToGcj02(double lat, double lon, double& outLat, double& outLon)
{
  constexpr double a = 6378245.0;           // Krasovsky 1940 semi-major axis
  constexpr double ee = 0.00669342162296594323;

  const bool outOfChina = (lon < 72.004 || lon > 137.8347 || lat < 0.8293 || lat > 55.8271);
  if (outOfChina)
  {
    outLat = lat;
    outLon = lon;
    return;
  }

  const double x = lon - 105.0;
  const double y = lat - 35.0;

  double dLat = -100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * std::sqrt(std::abs(x));
  dLat += (20.0 * std::sin(6.0 * x * kPi) + 20.0 * std::sin(2.0 * x * kPi)) * 2.0 / 3.0;
  dLat += (20.0 * std::sin(y * kPi) + 40.0 * std::sin(y / 3.0 * kPi)) * 2.0 / 3.0;
  dLat += (160.0 * std::sin(y / 12.0 * kPi) + 320.0 * std::sin(y * kPi / 30.0)) * 2.0 / 3.0;

  double dLon = 300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * std::sqrt(std::abs(x));
  dLon += (20.0 * std::sin(6.0 * x * kPi) + 20.0 * std::sin(2.0 * x * kPi)) * 2.0 / 3.0;
  dLon += (20.0 * std::sin(x * kPi) + 40.0 * std::sin(x / 3.0 * kPi)) * 2.0 / 3.0;
  dLon += (150.0 * std::sin(x / 12.0 * kPi) + 300.0 * std::sin(x / 30.0 * kPi)) * 2.0 / 3.0;

  const double radLat = lat / 180.0 * kPi;
  double magic = std::sin(radLat);
  magic = 1 - ee * magic * magic;
  const double sqrtMagic = std::sqrt(magic);

  outLat = lat + (dLat * 180.0) / ((a * (1 - ee)) / (magic * sqrtMagic) * kPi);
  outLon = lon + (dLon * 180.0) / (a / sqrtMagic * std::cos(radLat) * kPi);
}

double ULogMapWidget::lonToTileX(double lon, int zoom)
{
  return (lon + 180.0) / 360.0 * std::pow(2.0, zoom);
}

double ULogMapWidget::latToTileY(double lat, int zoom)
{
  const double r = lat * kPi / 180.0;
  return (1.0 - std::log(std::tan(r) + 1.0 / std::cos(r)) / kPi) / 2.0 * std::pow(2.0, zoom);
}

double ULogMapWidget::tileXToLon(double x, int zoom)
{
  return x / std::pow(2.0, zoom) * 360.0 - 180.0;
}

double ULogMapWidget::tileYToLat(double y, int zoom)
{
  const double n = kPi - 2.0 * kPi * y / std::pow(2.0, zoom);
  return 180.0 / kPi * std::atan(0.5 * (std::exp(n) - std::exp(-n)));
}

QPointF ULogMapWidget::projected(const ULogGpsFix& fix, int zoom) const
{
  double lat = fix.lat;
  double lon = fix.lon;
  if (sourceUsesGcj02())
  {
    wgs84ToGcj02(fix.lat, fix.lon, lat, lon);
  }
  return QPointF(lonToTileX(lon, zoom), latToTileY(lat, zoom));
}

void ULogMapWidget::rebuildProjectedTrack()
{
  _projected.clear();
  _projected.reserve(_track.size());
  for (const ULogGpsFix& fix : _track)
  {
    _projected.append(projected(fix, _zoom));
  }
  _projectedValid = true;
}

void ULogMapWidget::setTrack(const QVector<ULogGpsFix>& track)
{
  _track = track;
  _projectedValid = false;
  if (!_track.isEmpty())
  {
    zoomToTrack();
  }
  update();
}

void ULogMapWidget::clearTrack()
{
  _track.clear();
  _projected.clear();
  _projectedValid = false;
  _vehicleVisible = false;
  update();
}

void ULogMapWidget::setVehicle(double lat, double lon, double yawDeg, bool visible)
{
  _vehicle.lat = lat;
  _vehicle.lon = lon;
  _vehicleYawDeg = yawDeg;
  _vehicleVisible = visible;

  if (visible && _followVehicle)
  {
    _centerTile = projected(_vehicle, _zoom);
    _hasCenter = true;
  }
  update();
}

void ULogMapWidget::setVehicleIconSize(int pixels)
{
  _vehicleIconSize = std::max(8, std::min(120, pixels));
  update();
}

void ULogMapWidget::setFollowVehicle(bool follow)
{
  _followVehicle = follow;
  if (follow && _vehicleVisible)
  {
    _centerTile = projected(_vehicle, _zoom);
    _hasCenter = true;
  }
  update();
}

void ULogMapWidget::setMapSource(MapSource source)
{
  if (_source == source)
  {
    return;
  }
  const bool datumChanged = sourceUsesGcj02();
  _source = source;
  // Cached tiles belong to the previous provider.
  _tiles.clear();
  _pending.clear();
  // Switching between WGS-84 and GCJ-02 providers moves every point.
  if (datumChanged != sourceUsesGcj02())
  {
    _projectedValid = false;
  }
  update();
}

void ULogMapWidget::zoomToTrack()
{
  if (_track.isEmpty())
  {
    return;
  }

  double latMin = 90.0;
  double latMax = -90.0;
  double lonMin = 180.0;
  double lonMax = -180.0;
  for (const ULogGpsFix& f : _track)
  {
    double lat = f.lat;
    double lon = f.lon;
    if (sourceUsesGcj02())
    {
      wgs84ToGcj02(f.lat, f.lon, lat, lon);
    }
    latMin = std::min(latMin, lat);
    latMax = std::max(latMax, lat);
    lonMin = std::min(lonMin, lon);
    lonMax = std::max(lonMax, lon);
  }

  const int w = std::max(1, width());
  const int h = std::max(1, height());

  // Largest zoom at which the whole track still fits on screen.
  int best = kMinZoom;
  for (int z = kMaxZoom; z >= kMinZoom; --z)
  {
    const double dx = std::abs(lonToTileX(lonMax, z) - lonToTileX(lonMin, z)) * kTileSize;
    const double dy = std::abs(latToTileY(latMin, z) - latToTileY(latMax, z)) * kTileSize;
    if (dx <= w * 0.85 && dy <= h * 0.85)
    {
      best = z;
      break;
    }
  }
  _zoom = best;

  const double centreLat = (latMin + latMax) / 2.0;
  const double centreLon = (lonMin + lonMax) / 2.0;
  _centerTile = QPointF(lonToTileX(centreLon, _zoom), latToTileY(centreLat, _zoom));
  _hasCenter = true;
  _projectedValid = false;
  update();
}

QString ULogMapWidget::tileKey(int x, int y, int zoom) const
{
  return QString("%1/%2/%3/%4").arg(static_cast<int>(_source)).arg(zoom).arg(x).arg(y);
}

void ULogMapWidget::requestTile(int x, int y, int zoom)
{
  const QString key = tileKey(x, y, zoom);
  if (_tiles.contains(key) || _pending.contains(key))
  {
    return;
  }
  const QString url = tileUrl(x, y, zoom);
  if (url.isEmpty())
  {
    return;
  }

  QNetworkRequest request{ QUrl(url) };
  // Tile servers reject requests without a browser-like User-Agent.
  request.setHeader(QNetworkRequest::UserAgentHeader, "Mozilla/5.0 Autopilot_Tools");
  request.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::NoLessSafeRedirectPolicy);
  request.setAttribute(QNetworkRequest::User, key);

  _pending.insert(key);
  _network->get(request);
}

void ULogMapWidget::onTileFetched(QNetworkReply* reply)
{
  reply->deleteLater();
  const QString key = reply->request().attribute(QNetworkRequest::User).toString();
  _pending.remove(key);

  if (reply->error() != QNetworkReply::NoError)
  {
    return;  // leave the tile blank; the grid still shows where it belongs
  }

  QPixmap pixmap;
  if (!pixmap.loadFromData(reply->readAll()))
  {
    return;
  }

  // Crude cap: once full, drop everything and start over rather than
  // tracking per-tile age - panning refetches only what's on screen.
  if (_tiles.size() > kMaxCachedTiles)
  {
    _tiles.clear();
  }
  _tiles.insert(key, pixmap);
  update();
}

void ULogMapWidget::resizeEvent(QResizeEvent* event)
{
  QWidget::resizeEvent(event);
  update();
}

void ULogMapWidget::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.fillRect(rect(), QColor(0x20, 0x20, 0x20));

  if (!_hasCenter)
  {
    painter.setPen(palette().color(QPalette::PlaceholderText));
    painter.drawText(rect(), Qt::AlignCenter,
                      _track.isEmpty() ? "No GPS track in this log (needs vehicle_gps_position with fix_type >= 3)."
                                        : "Loading map...");
    return;
  }

  const double scale = std::pow(2.0, _zoom);
  const QPointF centrePix(_centerTile.x() * kTileSize, _centerTile.y() * kTileSize);
  const QPointF origin(width() / 2.0 - centrePix.x(), height() / 2.0 - centrePix.y());

  // Tiles covering the viewport.
  const int firstX = static_cast<int>(std::floor(-origin.x() / kTileSize));
  const int firstY = static_cast<int>(std::floor(-origin.y() / kTileSize));
  const int lastX = static_cast<int>(std::floor((width() - origin.x()) / kTileSize));
  const int lastY = static_cast<int>(std::floor((height() - origin.y()) / kTileSize));
  const int maxIndex = static_cast<int>(scale) - 1;

  for (int ty = firstY; ty <= lastY; ++ty)
  {
    for (int tx = firstX; tx <= lastX; ++tx)
    {
      if (ty < 0 || ty > maxIndex)
      {
        continue;  // past the poles
      }
      // Wrap in longitude so panning across the date line still works.
      int wrappedX = tx % (maxIndex + 1);
      if (wrappedX < 0)
      {
        wrappedX += maxIndex + 1;
      }

      const QRectF dest(origin.x() + tx * kTileSize, origin.y() + ty * kTileSize, kTileSize, kTileSize);
      const QString key = tileKey(wrappedX, ty, _zoom);
      const auto it = _tiles.constFind(key);
      if (it != _tiles.constEnd())
      {
        painter.drawPixmap(dest, *it, QRectF(0, 0, kTileSize, kTileSize));
      }
      else
      {
        painter.fillRect(dest, QColor(0x2b, 0x2b, 0x2b));
        painter.setPen(QColor(0x3a, 0x3a, 0x3a));
        painter.drawRect(dest);
        requestTile(wrappedX, ty, _zoom);
      }
    }
  }

  // Trajectory.
  if (!_track.isEmpty())
  {
    if (!_projectedValid)
    {
      const_cast<ULogMapWidget*>(this)->rebuildProjectedTrack();
    }

    QPolygonF path;
    path.reserve(_projected.size());
    for (const QPointF& p : _projected)
    {
      path.append(QPointF(origin.x() + p.x() * kTileSize, origin.y() + p.y() * kTileSize));
    }

    painter.setRenderHint(QPainter::Antialiasing, true);
    // Dark casing under a bright line, so the track stays readable over
    // both satellite imagery and pale street maps.
    painter.setPen(QPen(QColor(0, 0, 0, 160), 5.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPolyline(path);
    painter.setPen(QPen(QColor(0xff, 0x3d, 0x00), 2.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPolyline(path);

    if (!path.isEmpty())
    {
      painter.setPen(QPen(Qt::black, 1.5));
      painter.setBrush(QColor(0x2e, 0xb8, 0x2e));
      painter.drawEllipse(path.first(), 6.0, 6.0);
      painter.setBrush(QColor(0xc9, 0x2b, 0x2b));
      painter.drawEllipse(path.last(), 6.0, 6.0);
    }
  }

  // Replay marker.
  if (_vehicleVisible)
  {
    const QPointF tile = projected(_vehicle, _zoom);
    const QPointF pos(origin.x() + tile.x() * kTileSize, origin.y() + tile.y() * kTileSize);

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.translate(pos);
    painter.rotate(_vehicleYawDeg);  // 0 = north = up on a web-Mercator map

    const double span = _vehicleIconSize / 2.0;
    const double arm = span * 0.72;   // motor offset on each axis
    const double rotor = span * 0.30;

    // Halo, so the silhouette stays visible over dark satellite imagery.
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 0, 0, 55));
    painter.drawEllipse(QPointF(0, 0), span * 1.05, span * 1.05);

    painter.setPen(QPen(QColor(0, 0, 0, 200), 3.0, Qt::SolidLine, Qt::RoundCap));
    for (int i = 0; i < 4; ++i)
    {
      const double dx = (i == 0 || i == 1) ? arm : -arm;
      const double dy = (i == 0 || i == 3) ? -arm : arm;
      painter.drawLine(QPointF(0, 0), QPointF(dx, dy));
    }
    painter.setPen(QPen(QColor(0xff, 0xff, 0xff), 1.6, Qt::SolidLine, Qt::RoundCap));
    for (int i = 0; i < 4; ++i)
    {
      const double dx = (i == 0 || i == 1) ? arm : -arm;
      const double dy = (i == 0 || i == 3) ? -arm : arm;
      const bool front = (dy < 0);
      painter.setBrush(front ? QColor(0xff, 0x8a, 0x3d) : QColor(0xd8, 0xdc, 0xe4));
      painter.drawLine(QPointF(0, 0), QPointF(dx, dy));
      painter.drawEllipse(QPointF(dx, dy), rotor, rotor);
    }

    // Nose arrow.
    painter.setPen(QPen(QColor(0, 0, 0, 200), 1.0));
    painter.setBrush(QColor(0xff, 0x8a, 0x3d));
    QPolygonF nose;
    nose << QPointF(0, -span * 1.05) << QPointF(-span * 0.24, -span * 0.45) << QPointF(span * 0.24, -span * 0.45);
    painter.drawPolygon(nose);
    painter.restore();
  }

  // Scale/─attribution strip.
  painter.setRenderHint(QPainter::Antialiasing, false);
  const QString info = QString("%1  |  zoom %2  |  %3 fixes")
                            .arg(mapSourceName(_source))
                            .arg(_zoom)
                            .arg(_track.size());
  const QRect strip(0, height() - 18, width(), 18);
  painter.fillRect(strip, QColor(0, 0, 0, 130));
  painter.setPen(Qt::white);
  painter.drawText(strip.adjusted(6, 0, -6, 0), Qt::AlignVCenter | Qt::AlignLeft, info);
}

void ULogMapWidget::wheelEvent(QWheelEvent* event)
{
  if (!_hasCenter)
  {
    return;
  }
  const int steps = event->angleDelta().y() > 0 ? 1 : -1;
  const int newZoom = std::min(kMaxZoom, std::max(kMinZoom, _zoom + steps));
  if (newZoom == _zoom)
  {
    return;
  }

#if QT_VERSION >= QT_VERSION_CHECK(5, 14, 0)
  const QPointF pos = event->position();
#else
  const QPointF pos = event->posF();
#endif

  // Keep the geographic point under the cursor fixed across the zoom.
  const double scale = std::pow(2.0, _zoom);
  const QPointF origin(width() / 2.0 - _centerTile.x() * kTileSize, height() / 2.0 - _centerTile.y() * kTileSize);
  const QPointF anchorTile((pos.x() - origin.x()) / kTileSize, (pos.y() - origin.y()) / kTileSize);
  const double lon = tileXToLon(anchorTile.x(), _zoom);
  const double lat = tileYToLat(anchorTile.y(), _zoom);
  Q_UNUSED(scale)

  _zoom = newZoom;
  const QPointF anchorAfter(lonToTileX(lon, _zoom), latToTileY(lat, _zoom));
  const QPointF viewCentreOffset((width() / 2.0 - pos.x()) / kTileSize, (height() / 2.0 - pos.y()) / kTileSize);
  _centerTile = anchorAfter + viewCentreOffset;

  _projectedValid = false;
  update();
  event->accept();
}

void ULogMapWidget::mousePressEvent(QMouseEvent* event)
{
  if (event->button() == Qt::LeftButton && _hasCenter)
  {
    _panning = true;
    _panStart = event->pos();
    _panCenterStart = _centerTile;
    setCursor(Qt::ClosedHandCursor);
  }
}

void ULogMapWidget::mouseMoveEvent(QMouseEvent* event)
{
  if (!_panning)
  {
    return;
  }
  const QPoint delta = event->pos() - _panStart;
  _centerTile = _panCenterStart - QPointF(delta.x() / static_cast<double>(kTileSize),
                                           delta.y() / static_cast<double>(kTileSize));
  update();
}

void ULogMapWidget::mouseReleaseEvent(QMouseEvent* event)
{
  if (event->button() == Qt::LeftButton && _panning)
  {
    _panning = false;
    unsetCursor();
  }
}
