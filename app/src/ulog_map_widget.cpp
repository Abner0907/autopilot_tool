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
#include <limits>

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
  // Hover feedback for the compass, which is clickable.
  setMouseTracking(true);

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

  // The lowest fix is the ground datum for the 3D view - GPS altitude is
  // above the ellipsoid, which would put the whole flight kilometres up.
  _altMin = 0.0;
  _altMax = 0.0;
  if (!_track.isEmpty())
  {
    _altMin = _altMax = _track.first().altMeters;
    for (const ULogGpsFix& fix : _track)
    {
      _altMin = std::min(_altMin, fix.altMeters);
      _altMax = std::max(_altMax, fix.altMeters);
    }
  }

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

void ULogMapWidget::setVehicle(double lat, double lon, double altMeters, double yawDeg, bool visible)
{
  _vehicle.lat = lat;
  _vehicle.lon = lon;
  _vehicle.altMeters = altMeters;
  _vehicleYawDeg = yawDeg;
  _vehicleVisible = visible;

  if (visible && _followVehicle)
  {
    recentreOnVehicle();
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
    recentreOnVehicle();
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
  _tileOrder.clear();
  _pending.clear();
  _missing.clear();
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
  // Tilted, perspective pushes the far half of the track outwards, so the
  // fit computed for a top-down view crops it.
  _zoom = (_viewMode == Tilted3D && _tiltDeg > 25.0) ? std::max(kMinZoom, best - 1) : best;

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

int ULogMapWidget::maxTileZoom() const
{
  // Beyond these the providers return an error rather than imagery.
  return sourceUsesGcj02() ? 18 : 21;
}

bool ULogMapWidget::cachedTile(int x, int y, int zoom, QPixmap* pixmap, QRectF* source) const
{
  const auto exact = _tiles.constFind(tileKey(x, y, zoom));
  if (exact != _tiles.constEnd())
  {
    *pixmap = *exact;
    *source = QRectF(0, 0, kTileSize, kTileSize);
    return true;
  }

  // Walk up the pyramid: one tile at zoom-n covers 2^n tiles here, so the
  // matching quarter (or sixteenth, ...) of it can stand in - blurry, but
  // continuous. This is what stops the map blanking out on every zoom
  // change, and what keeps something on screen past the provider's own
  // maximum zoom.
  for (int up = 1; up <= 8 && zoom - up >= kMinZoom; ++up)
  {
    const int factor = 1 << up;
    const int ancestorX = (x >= 0 ? x : x - factor + 1) / factor;
    const int ancestorY = (y >= 0 ? y : y - factor + 1) / factor;
    const auto it = _tiles.constFind(tileKey(ancestorX, ancestorY, zoom - up));
    if (it == _tiles.constEnd())
    {
      continue;
    }
    const double part = static_cast<double>(kTileSize) / factor;
    *source = QRectF((x - ancestorX * factor) * part, (y - ancestorY * factor) * part, part, part);
    *pixmap = *it;
    return true;
  }
  return false;
}

void ULogMapWidget::requestTile(int x, int y, int zoom)
{
  if (zoom > maxTileZoom())
  {
    return;  // nothing to fetch up here; cachedTile() upscales instead
  }
  const QString key = tileKey(x, y, zoom);
  if (_tiles.contains(key) || _pending.contains(key) || _missing.contains(key))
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
    // "This tile does not exist" is permanent - remember it, or every
    // repaint asks for it again. A timeout or a dropped connection is
    // not, so those stay retryable.
    if (reply->error() == QNetworkReply::ContentNotFoundError ||
        reply->error() == QNetworkReply::ContentAccessDenied ||
        reply->error() == QNetworkReply::ContentGoneError)
    {
      _missing.insert(key);
    }
    return;
  }

  QPixmap pixmap;
  if (!pixmap.loadFromData(reply->readAll()))
  {
    return;
  }

  // Evict oldest-first. Clearing the whole cache (which is what this did)
  // threw away the lower-zoom tiles the fallback needs, so a busy view -
  // the tilted 3D one asks for hundreds of tiles at once - spent its time
  // refetching what it had just discarded.
  _tiles.insert(key, pixmap);
  _tileOrder.append(key);
  while (_tileOrder.size() > kMaxCachedTiles)
  {
    const QString oldest = _tileOrder.takeFirst();
    if (oldest != key)
    {
      _tiles.remove(oldest);
    }
  }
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

  if (_viewMode == Tilted3D)
  {
    paintTilted(painter);
  }
  else
  {
    paintFlat(painter);
  }

  paintOffscreenHint(painter);
  paintCompass(painter);

  // Scale/attribution strip.
  painter.setRenderHint(QPainter::Antialiasing, false);
  QString info = QString("%1  |  zoom %2  |  %3 fixes").arg(mapSourceName(_source)).arg(_zoom).arg(_track.size());
  if (_viewMode == Tilted3D)
  {
    info += QString("  |  3D tilt %1%2  |  alt x%3")
                .arg(_tiltDeg, 0, 'f', 0)
                .arg(QChar(ushort(0x00B0)))
                .arg(_altScale, 0, 'f', 1);
    if (!_track.isEmpty())
    {
      info += QString("  |  alt %1-%2 m").arg(_altMin, 0, 'f', 0).arg(_altMax, 0, 'f', 0);
    }
  }
  const QRect strip(0, height() - 18, width(), 18);
  painter.fillRect(strip, QColor(0, 0, 0, 130));
  painter.setPen(Qt::white);
  painter.drawText(strip.adjusted(6, 0, -6, 0), Qt::AlignVCenter | Qt::AlignLeft, info);
}

void ULogMapWidget::paintFlat(QPainter& painter)
{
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
      QPixmap pixmap;
      QRectF source;
      if (cachedTile(wrappedX, ty, _zoom, &pixmap, &source))
      {
        painter.drawPixmap(dest, pixmap, source);
      }
      else
      {
        painter.fillRect(dest, QColor(0x2b, 0x2b, 0x2b));
        painter.setPen(QColor(0x3a, 0x3a, 0x3a));
        painter.drawRect(dest);
      }
      requestTile(wrappedX, ty, _zoom);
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
    paintVehicleIcon(painter, QPointF(origin.x() + tile.x() * kTileSize, origin.y() + tile.y() * kTileSize),
                     _vehicleYawDeg);
  }
}

void ULogMapWidget::paintVehicleIcon(QPainter& painter, const QPointF& pos, double screenYawDeg)
{
  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.translate(pos);
  painter.rotate(screenYawDeg);  // 0 = north = up on a web-Mercator map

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

QPointF ULogMapWidget::Camera3D::project(double x, double y, double z, double* depth) const
{
  // Bearing first: rotate the world so the chosen compass direction runs
  // up the screen. A world direction d then appears at screen angle
  // d - bearing, which is what the compass rose and the vehicle icon's
  // heading both assume - rotating the world the other way leaves the
  // map turning against them.
  const double xr = x * cosBearing - y * sinBearing;
  const double yr = x * sinBearing + y * cosBearing;

  // Camera sits `distance` from the view centre, tilted back from
  // straight down; forward = (0, sinTilt, -cosTilt), up = (0, cosTilt,
  // sinTilt) in that rotated frame.
  const double dy = yr + distance * sinTilt;
  const double dz = z - distance * cosTilt;
  const double forward = dy * sinTilt - dz * cosTilt;
  const double up = dy * cosTilt + dz * sinTilt;

  *depth = forward;
  if (forward <= 1e-6)
  {
    return QPointF(0, 0);  // behind the camera; callers check the depth
  }
  return QPointF(screenCentre.x() + focal * xr / forward, screenCentre.y() - focal * up / forward);
}

bool ULogMapWidget::Camera3D::groundAt(const QPointF& screen, QPointF* world) const
{
  // Inverse of project() for z = 0: solve for the point on the ground
  // plane whose projection is `screen`.
  const double a = (screen.x() - screenCentre.x()) / focal;
  const double b = -(screen.y() - screenCentre.y()) / focal;

  const double denominator = b * sinTilt - cosTilt;
  if (std::abs(denominator) < 1e-9)
  {
    return false;  // parallel to the ground plane - the horizon
  }
  const double dy = -distance * cosTilt * (sinTilt + b * cosTilt) / denominator;
  const double forward = dy * sinTilt + distance * cosTilt * cosTilt;
  if (forward <= 1e-6)
  {
    return false;  // above the horizon, or behind the camera
  }

  const double yr = dy - distance * sinTilt;
  const double xr = a * forward;
  // Inverse of project()'s bearing rotation.
  *world = QPointF(xr * cosBearing + yr * sinBearing, -xr * sinBearing + yr * cosBearing);
  return true;
}

ULogMapWidget::Camera3D ULogMapWidget::camera3D() const
{
  Camera3D camera;
  const double tilt = _tiltDeg * kPi / 180.0;
  const double bearing = _bearingDeg * kPi / 180.0;
  camera.sinTilt = std::sin(tilt);
  camera.cosTilt = std::cos(tilt);
  camera.sinBearing = std::sin(bearing);
  camera.cosBearing = std::cos(bearing);
  // focal == distance keeps the scale at the view centre identical to the
  // flat view, so tilting does not change how big the map looks there.
  camera.distance = std::max(1.0, height() * 1.6);
  camera.focal = camera.distance;
  camera.screenCentre = QPointF(width() / 2.0, height() / 2.0);
  return camera;
}

double ULogMapWidget::metresToPixels(double lat) const
{
  // Web-Mercator ground resolution: the projection stretches by 1/cos(lat).
  constexpr double kEquatorMetres = 40075016.686;
  const double latRad = lat * kPi / 180.0;
  return kTileSize * std::pow(2.0, _zoom) / (kEquatorMetres * std::max(0.01, std::cos(latRad)));
}

namespace
{
// Altitude ramp for the 3D track: cool at the bottom of the flight's
// range, warm at the top.
QColor altitudeColour(double fraction)
{
  fraction = std::max(0.0, std::min(1.0, fraction));
  // 210 deg (blue) -> 0 deg (red), the long way round through green.
  return QColor::fromHsvF((210.0 - 210.0 * fraction) / 360.0, 0.85, 1.0);
}

// Grows a projected tile quad slightly about its centre; without it,
// neighbouring quads leave hairline seams where their edges meet.
QPolygonF expandQuad(const QPolygonF& quad, double pixels)
{
  QPointF centre(0, 0);
  for (const QPointF& p : quad)
  {
    centre += p;
  }
  centre /= static_cast<double>(quad.size());

  QPolygonF out;
  for (const QPointF& p : quad)
  {
    const QPointF d = p - centre;
    const double length = std::sqrt(d.x() * d.x() + d.y() * d.y());
    out << (length > 1e-6 ? p + d * (pixels / length) : p);
  }
  return out;
}
}  // namespace

void ULogMapWidget::paintTilted(QPainter& painter)
{
  const Camera3D camera = camera3D();
  const int maxIndex = static_cast<int>(std::pow(2.0, _zoom)) - 1;

  // Sky above the horizon, so the far edge of the ground does not just
  // stop against the background colour.
  QLinearGradient sky(QPointF(0, 0), QPointF(0, height()));
  sky.setColorAt(0.0, QColor(0x0d, 0x12, 0x1c));
  sky.setColorAt(1.0, QColor(0x1c, 0x24, 0x33));
  painter.fillRect(rect(), sky);

  // Ground area to cover: the four screen corners projected back onto the
  // plane. Corners that fall above the horizon give no intersection, so
  // the range is clamped to something finite either way.
  double minX = 0.0, maxX = 0.0, minY = 0.0, maxY = 0.0;
  bool haveBounds = false;
  const QPointF corners[] = { QPointF(0, 0), QPointF(width(), 0), QPointF(0, height()), QPointF(width(), height()) };
  for (const QPointF& corner : corners)
  {
    QPointF world;
    if (!camera.groundAt(corner, &world))
    {
      continue;
    }
    if (!haveBounds)
    {
      minX = maxX = world.x();
      minY = maxY = world.y();
      haveBounds = true;
      continue;
    }
    minX = std::min(minX, world.x());
    maxX = std::max(maxX, world.x());
    minY = std::min(minY, world.y());
    maxY = std::max(maxY, world.y());
  }
  if (!haveBounds)
  {
    minX = -width();
    maxX = width();
    minY = -height();
    maxY = height();
  }

  // Distant ground is drawn at a steep angle and costs a tile fetch per
  // square, so the far side is capped rather than followed to the horizon.
  const double reach = std::max(width(), height()) * 3.0;
  minX = std::max(minX, -reach);
  maxX = std::min(maxX, reach);
  minY = std::max(minY, -reach);
  maxY = std::min(maxY, reach);

  const int firstX = static_cast<int>(std::floor(_centerTile.x() + minX / kTileSize));
  const int lastX = static_cast<int>(std::floor(_centerTile.x() + maxX / kTileSize));
  // World Y is north, tile Y grows south, so the ranges swap.
  const int firstY = static_cast<int>(std::floor(_centerTile.y() - maxY / kTileSize));
  const int lastY = static_cast<int>(std::floor(_centerTile.y() - minY / kTileSize));

  painter.setRenderHint(QPainter::SmoothPixmapTransform, true);
  painter.setRenderHint(QPainter::Antialiasing, false);

  constexpr int kMaxTilesPerPaint = 400;
  int drawn = 0;
  for (int ty = firstY; ty <= lastY && drawn < kMaxTilesPerPaint; ++ty)
  {
    if (ty < 0 || ty > maxIndex)
    {
      continue;  // past the poles
    }
    for (int tx = firstX; tx <= lastX && drawn < kMaxTilesPerPaint; ++tx)
    {
      int wrappedX = tx % (maxIndex + 1);
      if (wrappedX < 0)
      {
        wrappedX += maxIndex + 1;
      }

      // Tile corners on the ground plane, in world units.
      const double x0 = (tx - _centerTile.x()) * kTileSize;
      const double x1 = x0 + kTileSize;
      const double y0 = (_centerTile.y() - ty) * kTileSize;
      const double y1 = y0 - kTileSize;

      QPolygonF quad;
      bool visible = true;
      const double cornerX[] = { x0, x1, x1, x0 };
      const double cornerY[] = { y0, y0, y1, y1 };
      for (int i = 0; i < 4 && visible; ++i)
      {
        double depth = 0.0;
        const QPointF p = camera.project(cornerX[i], cornerY[i], 0.0, &depth);
        // A tile straddling the horizon cannot be drawn as one quad.
        visible = depth > camera.distance * 0.08;
        quad << p;
      }
      if (!visible || !quad.boundingRect().intersects(QRectF(rect())))
      {
        continue;
      }

      ++drawn;
      requestTile(wrappedX, ty, _zoom);

      QPixmap pixmap;
      QRectF source;
      if (!cachedTile(wrappedX, ty, _zoom, &pixmap, &source))
      {
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(0x2b, 0x2b, 0x2b));
        painter.drawPolygon(quad);
        continue;
      }

      QTransform transform;
      QPolygonF sourceQuad;
      sourceQuad << QPointF(0, 0) << QPointF(kTileSize, 0) << QPointF(kTileSize, kTileSize)
                  << QPointF(0, kTileSize);
      if (!QTransform::quadToQuad(sourceQuad, expandQuad(quad, 0.6), transform))
      {
        continue;
      }
      painter.save();
      painter.setTransform(transform, /*combine=*/true);
      painter.drawPixmap(QRectF(0, 0, kTileSize, kTileSize), pixmap, source);
      painter.restore();
    }
  }

  painter.setRenderHint(QPainter::Antialiasing, true);

  // Trajectory, lifted to its logged altitude above the ground plane.
  if (!_track.isEmpty())
  {
    if (!_projectedValid)
    {
      rebuildProjectedTrack();
    }

    const double perMetre = metresToPixels(_track.first().lat) * _altScale;
    const double altSpan = std::max(1.0, _altMax - _altMin);

    QVector<QPointF> air(_projected.size());
    QVector<QPointF> ground(_projected.size());
    QVector<bool> ok(_projected.size(), false);
    for (int i = 0; i < _projected.size(); ++i)
    {
      const double x = (_projected[i].x() - _centerTile.x()) * kTileSize;
      const double y = (_centerTile.y() - _projected[i].y()) * kTileSize;
      const double z = (_track[i].altMeters - _altMin) * perMetre;
      double airDepth = 0.0;
      double groundDepth = 0.0;
      air[i] = camera.project(x, y, z, &airDepth);
      ground[i] = camera.project(x, y, 0.0, &groundDepth);
      ok[i] = airDepth > camera.distance * 0.05 && groundDepth > camera.distance * 0.05;
    }

    // Ground shadow first, then the drop lines, then the path itself.
    painter.setPen(QPen(QColor(0, 0, 0, 110), 2.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    for (int i = 1; i < ground.size(); ++i)
    {
      if (ok[i] && ok[i - 1])
      {
        painter.drawLine(ground[i - 1], ground[i]);
      }
    }

    // Every ~2 s of flight is enough to read the profile without turning
    // the view into a solid curtain.
    const int postStep = std::max(1, static_cast<int>(_projected.size() / 120));
    painter.setPen(QPen(QColor(0xff, 0xff, 0xff, 45), 1.0));
    for (int i = 0; i < air.size(); i += postStep)
    {
      if (ok[i])
      {
        painter.drawLine(ground[i], air[i]);
      }
    }

    for (int i = 1; i < air.size(); ++i)
    {
      if (!ok[i] || !ok[i - 1])
      {
        continue;
      }
      const double fraction = (_track[i].altMeters - _altMin) / altSpan;
      painter.setPen(QPen(QColor(0, 0, 0, 140), 4.5, Qt::SolidLine, Qt::RoundCap));
      painter.drawLine(air[i - 1], air[i]);
      painter.setPen(QPen(altitudeColour(fraction), 2.5, Qt::SolidLine, Qt::RoundCap));
      painter.drawLine(air[i - 1], air[i]);
    }

    if (!air.isEmpty() && ok.first() && ok.last())
    {
      painter.setPen(QPen(Qt::black, 1.5));
      painter.setBrush(QColor(0x2e, 0xb8, 0x2e));
      painter.drawEllipse(air.first(), 5.0, 5.0);
      painter.setBrush(QColor(0xc9, 0x2b, 0x2b));
      painter.drawEllipse(air.last(), 5.0, 5.0);
    }
  }

  // Replay marker, floating at its altitude over its own shadow.
  if (_vehicleVisible)
  {
    const QPointF tile = projected(_vehicle, _zoom);
    const double x = (tile.x() - _centerTile.x()) * kTileSize;
    const double y = (_centerTile.y() - tile.y()) * kTileSize;
    const double perMetre = metresToPixels(_vehicle.lat) * _altScale;
    const double z = std::max(0.0, _vehicle.altMeters - _altMin) * perMetre;

    double airDepth = 0.0;
    double groundDepth = 0.0;
    const QPointF air = camera.project(x, y, z, &airDepth);
    const QPointF ground = camera.project(x, y, 0.0, &groundDepth);
    if (airDepth > camera.distance * 0.05 && groundDepth > camera.distance * 0.05)
    {
      painter.setPen(Qt::NoPen);
      painter.setBrush(QColor(0, 0, 0, 90));
      painter.drawEllipse(ground, _vehicleIconSize * 0.28, _vehicleIconSize * 0.28 * std::cos(_tiltDeg * kPi / 180.0));
      painter.setPen(QPen(QColor(0xff, 0xff, 0xff, 120), 1.0, Qt::DashLine));
      painter.drawLine(ground, air);
      // The icon stays screen-facing (a flat sprite); only its heading is
      // corrected for the map's bearing.
      paintVehicleIcon(painter, air, _vehicleYawDeg - _bearingDeg);
    }
  }
}

void ULogMapWidget::paintOffscreenHint(QPainter& painter)
{
  if (!_vehicleVisible || !_hasCenter)
  {
    return;
  }

  // Where the marker is relative to the view centre, in world units
  // (X east, Y north) at the current zoom.
  const QPointF tile = projected(_vehicle, _zoom);
  const double east = (tile.x() - _centerTile.x()) * kTileSize;
  const double north = (_centerTile.y() - tile.y()) * kTileSize;

  const double bearing = (_viewMode == Tilted3D) ? _bearingDeg * kPi / 180.0 : 0.0;
  const double xr = east * std::cos(bearing) - north * std::sin(bearing);
  const double yr = east * std::sin(bearing) + north * std::cos(bearing);

  const QRectF view(0, 0, width(), height() - 18);
  const QPointF centre = view.center();

  // On screen and in front of the camera: nothing to point at.
  QPointF marker;
  bool onScreen = false;
  if (_viewMode == Tilted3D)
  {
    const Camera3D camera = camera3D();
    const double perMetre = metresToPixels(_vehicle.lat) * _altScale;
    double depth = 0.0;
    marker = camera.project(east, north, std::max(0.0, _vehicle.altMeters - _altMin) * perMetre, &depth);
    onScreen = depth > camera.distance * 0.05 && view.contains(marker);
  }
  else
  {
    marker = QPointF(centre.x() + xr, centre.y() - yr);
    onScreen = view.contains(marker);
  }
  if (onScreen)
  {
    return;
  }

  // Point along the ground offset rather than along the projected
  // position: behind the camera the projection is meaningless, but the
  // rotated world offset still says which way to look.
  QPointF direction(xr, -yr);
  const double length = std::sqrt(direction.x() * direction.x() + direction.y() * direction.y());
  if (length < 1e-6)
  {
    return;
  }
  direction /= length;

  // Walk out from the centre until the arrow hits the inset edge.
  const QRectF inset = view.adjusted(34, 34, -34, -34);
  const double stepX = direction.x() != 0.0
                            ? ((direction.x() > 0 ? inset.right() : inset.left()) - centre.x()) / direction.x()
                            : std::numeric_limits<double>::max();
  const double stepY = direction.y() != 0.0
                            ? ((direction.y() > 0 ? inset.bottom() : inset.top()) - centre.y()) / direction.y()
                            : std::numeric_limits<double>::max();
  const QPointF edge = centre + direction * std::min(stepX, stepY);

  const double metres = length / std::max(1e-9, metresToPixels(_vehicle.lat));
  const QString label = metres >= 1000.0 ? QString("%1 km").arg(metres / 1000.0, 0, 'f', 1)
                                          : QString("%1 m").arg(metres, 0, 'f', 0);

  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.translate(edge);

  painter.save();
  painter.rotate(std::atan2(direction.y(), direction.x()) * 180.0 / kPi);
  QPolygonF arrow;
  arrow << QPointF(16, 0) << QPointF(-8, -10) << QPointF(-8, 10);
  painter.setPen(QPen(QColor(0, 0, 0, 200), 1.5));
  painter.setBrush(QColor(0xff, 0x8a, 0x3d));
  painter.drawPolygon(arrow);
  painter.restore();

  // Distance, always upright so it stays readable whatever the bearing.
  const QRectF text(-42, 14, 84, 16);
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(0, 0, 0, 150));
  painter.drawRoundedRect(text, 4, 4);
  painter.setPen(QColor(0xff, 0xff, 0xff));
  painter.drawText(text, Qt::AlignCenter, label);
  painter.restore();
}

QRectF ULogMapWidget::compassRect() const
{
  constexpr double kMargin = 10.0;
  constexpr double kSize = 62.0;
  return QRectF(width() - kMargin - kSize, kMargin, kSize, kSize);
}

void ULogMapWidget::paintCompass(QPainter& painter)
{
  // The flat view is always north-up, so the indicator would say nothing.
  if (_viewMode != Tilted3D)
  {
    return;
  }

  const QRectF box = compassRect();
  const QPointF centre = box.center();
  const double radius = box.width() / 2.0 - 4.0;

  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);

  painter.setPen(QPen(QColor(0xff, 0xff, 0xff, 50), 1.0));
  painter.setBrush(QColor(0x1c, 0x1f, 0x26, 205));
  painter.drawEllipse(centre, box.width() / 2.0, box.height() / 2.0);

  // Ticks for the four cardinal directions, turned with the map: a
  // bearing of B degrees means the map faces B, so north sits at -B on
  // screen (measuring clockwise from straight up).
  painter.save();
  painter.translate(centre);
  painter.rotate(-_bearingDeg);

  painter.setPen(QPen(QColor(0xff, 0xff, 0xff, 70), 1.0));
  for (int i = 0; i < 4; ++i)
  {
    painter.save();
    painter.rotate(i * 90.0);
    painter.drawLine(QPointF(0, -radius), QPointF(0, -radius + (i == 0 ? 8.0 : 5.0)));
    painter.restore();
  }

  // Needle: warm half towards north, grey half towards south, so the
  // direction is readable at a glance without reading the label.
  painter.setPen(QPen(QColor(0, 0, 0, 160), 1.0));
  QPolygonF northHalf;
  northHalf << QPointF(0, -radius + 2) << QPointF(-7, 6) << QPointF(0, 0) << QPointF(7, 6);
  painter.setBrush(QColor(0xff, 0x8a, 0x3d));
  painter.drawPolygon(northHalf);

  QPolygonF southHalf;
  southHalf << QPointF(0, radius - 2) << QPointF(-7, 6) << QPointF(0, 0) << QPointF(7, 6);
  painter.setBrush(QColor(0xc8, 0xcc, 0xd4));
  painter.drawPolygon(southHalf);
  painter.restore();

  // "N" rides around the rim with the needle but stays upright, which is
  // how a compass rose reads on every other map tool.
  const double northAngle = (-_bearingDeg - 90.0) * kPi / 180.0;  // 0 deg = +x, up = -90 deg
  const QPointF label(centre.x() + std::cos(northAngle) * (radius - 9.0),
                      centre.y() + std::sin(northAngle) * (radius - 9.0));
  QFont font = painter.font();
  font.setBold(true);
  font.setPointSizeF(std::max(7.5, font.pointSizeF() - 1.0));
  painter.setFont(font);
  painter.setPen(QColor(0xff, 0xff, 0xff));
  painter.drawText(QRectF(label.x() - 9, label.y() - 8, 18, 16), Qt::AlignCenter, "N");

  // Numbers underneath: which way the view faces, and how far it is
  // tilted from straight down.
  font.setBold(false);
  painter.setFont(font);
  // Wider than the rose, so it has to be pulled back inside the widget
  // rather than hanging off the right edge.
  QRectF text(box.left() - 14, box.bottom() + 2, box.width() + 28, 15);
  text.moveRight(std::min(text.right(), width() - 6.0));
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(0, 0, 0, 150));
  painter.drawRoundedRect(text, 4, 4);
  painter.setPen(QColor(0xe6, 0xe9, 0xef));
  painter.drawText(text, Qt::AlignCenter,
                    QString("%1%2  tilt %3%2")
                        .arg(_bearingDeg, 3, 'f', 0, QChar('0'))
                        .arg(QChar(ushort(0x00B0)))
                        .arg(_tiltDeg, 0, 'f', 0));
  painter.restore();
}

void ULogMapWidget::recentreOnVehicle()
{
  // Start from the marker's ground position - in the flat view that is
  // also where it is drawn, so there is nothing more to do.
  _centerTile = projected(_vehicle, _zoom);
  _hasCenter = true;
  if (_viewMode != Tilted3D)
  {
    return;
  }

  // Tilted, the marker is drawn one altitude above its ground position,
  // and that offset grows with the zoom - at zoom 21 a 20 m hover is
  // hundreds of pixels up the screen, which is exactly how the vehicle
  // ends up out of sight. So centre on where it is actually drawn.
  //
  // Solving project(e, n, z) == screen centre gives the offset the
  // vehicle's ground point must have from the view centre: the sideways
  // term vanishes, and the along-view term works out as -z*tan(tilt) -
  // the higher the vehicle, the further "downhill" its shadow has to sit
  // for the model itself to land in the middle of the view.
  const double height3D = std::max(0.0, _vehicle.altMeters - _altMin) * metresToPixels(_vehicle.lat) * _altScale;
  const double tilt = _tiltDeg * kPi / 180.0;
  const double bearing = _bearingDeg * kPi / 180.0;
  const double along = -height3D * std::tan(tilt);

  const double east = along * std::sin(bearing);
  const double north = along * std::cos(bearing);
  _centerTile -= QPointF(east / kTileSize, -north / kTileSize);
}

void ULogMapWidget::centreOnVehicle()
{
  if (!_vehicleVisible)
  {
    return;
  }
  recentreOnVehicle();
  update();
}

void ULogMapWidget::setViewMode(ViewMode mode)
{
  if (_viewMode == mode)
  {
    return;
  }
  _viewMode = mode;
  update();
}

void ULogMapWidget::setTilt(double degrees)
{
  // Past ~70 degrees the ground fills the view with horizon-distance
  // tiles and the track flattens into the terrain, so it is capped.
  _tiltDeg = std::max(0.0, std::min(70.0, degrees));
  update();
}

void ULogMapWidget::setBearing(double degrees)
{
  _bearingDeg = std::fmod(std::fmod(degrees, 360.0) + 360.0, 360.0);
  update();
}

void ULogMapWidget::setAltitudeScale(double factor)
{
  _altScale = std::max(0.25, std::min(20.0, factor));
  update();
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

  if (_viewMode == Tilted3D)
  {
    // Anchor on the ground point under the cursor, exactly as the flat
    // view does - zooming about the view centre instead makes it far too
    // easy to leave the track behind and then not know where it went.
    //
    // The camera is defined in pixels-at-current-zoom and does not depend
    // on the zoom itself, so the cursor's world offset from the centre is
    // the same before and after; only the geographic point it lands on
    // has to be kept fixed.
    QPointF worldOffset;
    if (camera3D().groundAt(pos, &worldOffset))
    {
      const QPointF tileOffset(worldOffset.x() / kTileSize, -worldOffset.y() / kTileSize);
      const QPointF anchorTile = _centerTile + tileOffset;
      const double factor = std::pow(2.0, newZoom - _zoom);
      _centerTile = anchorTile * factor - tileOffset;
    }
    _zoom = newZoom;
    _projectedValid = false;
    update();
    event->accept();
    return;
  }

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
  // Clicking the compass turns the map back to north - the way out of a
  // disorienting bearing, without having to drag it back by hand.
  if (event->button() == Qt::LeftButton && _viewMode == Tilted3D && compassRect().contains(event->pos()))
  {
    setBearing(0.0);
    return;
  }

  if (event->button() == Qt::LeftButton && _hasCenter)
  {
    _panning = true;
    _panStart = event->pos();
    _panCenterStart = _centerTile;
    setCursor(Qt::ClosedHandCursor);
  }
  else if (event->button() == Qt::RightButton && _hasCenter && _viewMode == Tilted3D)
  {
    _orbiting = true;
    _orbitStart = event->pos();
    _orbitTiltStart = _tiltDeg;
    _orbitBearingStart = _bearingDeg;
    setCursor(Qt::SizeAllCursor);
  }
}

void ULogMapWidget::mouseMoveEvent(QMouseEvent* event)
{
  if (!_panning && !_orbiting)
  {
    // Signpost the compass as something you can click.
    if (_viewMode == Tilted3D && compassRect().contains(event->pos()))
    {
      setCursor(Qt::PointingHandCursor);
    }
    else
    {
      unsetCursor();
    }
  }

  if (_orbiting)
  {
    const QPoint delta = event->pos() - _orbitStart;
    setBearing(_orbitBearingStart + delta.x() * 0.4);
    setTilt(_orbitTiltStart - delta.y() * 0.25);
    return;
  }
  if (!_panning)
  {
    return;
  }

  if (_viewMode == Tilted3D)
  {
    // Drag the ground, not the screen: the same cursor travel has to move
    // the map much further near the horizon than it does close up.
    const Camera3D camera = camera3D();
    QPointF from;
    QPointF to;
    if (camera.groundAt(QPointF(_panStart), &from) && camera.groundAt(QPointF(event->pos()), &to))
    {
      const QPointF shift = from - to;
      // World Y is north; tile Y grows south.
      _centerTile = _panCenterStart + QPointF(shift.x() / kTileSize, -shift.y() / kTileSize);
      update();
    }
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
  else if (event->button() == Qt::RightButton && _orbiting)
  {
    _orbiting = false;
    unsetCursor();
  }
}
