#include "ulog_map_widget.h"
#include "screen_scaling.h"

#include <QDateTime>
#include <QDir>
#include <QNetworkAccessManager>
#include <QNetworkDiskCache>
#include <QStandardPaths>
#include <QNetworkRequest>
#include <QNetworkReply>
#include <QPainter>
#include <QClipboard>
#include <QGuiApplication>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QTimer>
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
// Past the provider's own deepest level (see maxTileZoom()) there is no
// more imagery to fetch, so these last levels are the deepest tiles blown
// up - blurry, but they let the view get close enough to read a landing
// site or a metre-scale wobble in the track.
constexpr int kMaxZoom = 24;
// A 256x256 tile costs a quarter of a megabyte. The floor here is not
// taste, it is correctness: a tilted view covers the ground at several
// levels of detail at once and can want three hundred tiles for a single
// frame, and a cache smaller than one frame's working set spends every
// arrival evicting something still on screen - which is what made the map
// flash. Eviction also refuses to touch the frame being drawn, so this is
// a target rather than a hard ceiling.
constexpr int kMaxCachedTiles = 512;
constexpr int kEvictTo = 440;
// Tiles at or below this zoom are the fallback the whole view falls back
// on, and there are only ever a handful of them, so they are evicted
// last.
constexpr int kPinnedZoom = 8;
constexpr quint64 kPinBonus = Q_UINT64_C(1) << 40;

// Requests in flight at once. Browsers use six per host and the tile
// providers throttle well before that limit is doubled; going wider just
// converts imagery into 403s.
constexpr int kMaxInFlight = 6;
// A failed tile is retried with a growing delay, then given up on.
constexpr int kMaxAttempts = 6;
constexpr int kRetryBaseMs = 800;
constexpr int kRetryMaxMs = 30000;
// Repaints are batched at roughly 30 Hz once the view has settled, and
// much more loosely while tiles are still streaming in.
constexpr int kRepaintCoalesceMs = 33;
constexpr int kRepaintBusyMs = 125;

constexpr double kPi = 3.14159265358979323846;

double groundDistanceMetres(double lat1, double lon1, double lat2, double lon2);
}  // namespace

ULogMapWidget::ULogMapWidget(QWidget* parent) : QWidget(parent)
{
  setMinimumSize(ScreenScaling::scaled(320), ScreenScaling::scaled(240));
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  // Hover feedback for the compass, which is clickable.
  setMouseTracking(true);
  // Esc and Backspace drive the measure tool, which needs the keyboard
  // once the map has been clicked on.
  setFocusPolicy(Qt::ClickFocus);
  // Every paint covers the widget, so Qt need not clear it first.
  setAttribute(Qt::WA_OpaquePaintEvent, true);

  _network = new QNetworkAccessManager(this);
  connect(_network, &QNetworkAccessManager::finished, this, &ULogMapWidget::onTileFetched);

  // Tiles survive between sessions on disk, so reopening a log - or
  // coming back to one after the in-memory cache has turned over - draws
  // the map without waiting on the network at all.
  QNetworkDiskCache* diskCache = new QNetworkDiskCache(this);
  diskCache->setCacheDirectory(
      QDir(QStandardPaths::writableLocation(QStandardPaths::CacheLocation)).filePath("map_tiles"));
  diskCache->setMaximumCacheSize(256LL * 1024 * 1024);
  _network->setCache(diskCache);

  _repaintTimer = new QTimer(this);
  _repaintTimer->setSingleShot(true);
  connect(_repaintTimer, &QTimer::timeout, this, &ULogMapWidget::onRepaintTimeout);

  _retryTimer = new QTimer(this);
  _retryTimer->setSingleShot(true);
  connect(_retryTimer, &QTimer::timeout, this, &ULogMapWidget::onRetryTimeout);
}

void ULogMapWidget::onRepaintTimeout()
{
  update();
}

void ULogMapWidget::onRetryTimeout()
{
  // Only the ground layer asks for tiles, so it has to be rebuilt for
  // anything that has come out of its backoff to be queued again.
  invalidateGroundCache();
  update();
}

void ULogMapWidget::scheduleRepaint()
{
  if (_repaintTimer->isActive())
  {
    return;
  }
  // While a view is still filling in, tiles land faster than they are
  // worth redrawing for: batching them into one repaint every eighth of
  // a second is invisible to the eye and is the difference between a
  // loading log pegging a core and barely showing up.
  const bool streaming = !_pending.isEmpty() || !_wanted.isEmpty();
  _repaintTimer->start(streaming ? kRepaintBusyMs : kRepaintCoalesceMs);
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

void ULogMapWidget::gcj02ToWgs84(double lat, double lon, double& outLat, double& outLon)
{
  // GCJ-02's offset is a closed-form function of the WGS-84 point, but not
  // invertible in closed form. Applying it at the shifted point and
  // subtracting converges fast because the offset varies slowly: three
  // rounds put the result well inside a centimetre, far below the
  // hundreds of metres the shift itself is.
  outLat = lat;
  outLon = lon;
  for (int i = 0; i < 3; ++i)
  {
    double shiftedLat = 0.0;
    double shiftedLon = 0.0;
    wgs84ToGcj02(outLat, outLon, shiftedLat, shiftedLon);
    outLat += lat - shiftedLat;
    outLon += lon - shiftedLon;
  }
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
  _projectedAlt.clear();
  _projected.reserve(_track.size());
  _projectedAlt.reserve(_track.size());

  // A log holds a fix every tenth of a second; zoomed out, thousands of
  // them land on the same pixel. Dropping those costs nothing visually
  // and is what keeps the 3D view - which projects every kept point twice
  // per paint - responsive on a long flight.
  const double minStep = 0.7 / kTileSize;  // 0.7 px at this zoom
  const double minStepSq = minStep * minStep;

  // The web-Mercator scale is the same for every fix, so it is worth
  // hoisting the pow() out of a loop that runs once per logged position
  // on every zoom change.
  const double scale = std::pow(2.0, _zoom);
  const bool gcj02 = sourceUsesGcj02();

  for (int i = 0; i < _track.size(); ++i)
  {
    double lat = _track[i].lat;
    double lon = _track[i].lon;
    if (gcj02)
    {
      wgs84ToGcj02(_track[i].lat, _track[i].lon, lat, lon);
    }
    const double radians = lat * kPi / 180.0;
    const QPointF p((lon + 180.0) / 360.0 * scale,
                    (1.0 - std::log(std::tan(radians) + 1.0 / std::cos(radians)) / kPi) / 2.0 * scale);
    // The first and last fixes carry the start/end markers, so they are
    // always kept; a climb in place moves no pixels sideways but still
    // has to show up in the altitude profile.
    if (!_projected.isEmpty() && i + 1 < _track.size())
    {
      const QPointF d = p - _projected.last();
      const double altStep = std::abs(_track[i].altMeters - _projectedAlt.last());
      if (d.x() * d.x() + d.y() * d.y() < minStepSq && altStep < 0.5)
      {
        continue;
      }
    }
    _projected.append(p);
    _projectedAlt.append(static_cast<float>(_track[i].altMeters));
  }
  _projectedValid = true;
}

void ULogMapWidget::setTrack(const QVector<ULogGpsFix>& track, bool refit)
{
  _track = track;
  _projectedValid = false;
  ++_trackGeneration;
  invalidateCaches();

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

  // Without a centre there is nothing on screen at all, so the first
  // track always frames itself even when the caller did not ask.
  if (!_track.isEmpty() && (refit || !_hasCenter))
  {
    zoomToTrack();
  }
  update();
}

void ULogMapWidget::clearTrack(bool resetView)
{
  _track.clear();
  _projected.clear();
  _projectedAlt.clear();
  _projectedValid = false;
  ++_trackGeneration;
  invalidateCaches();
  _vehicleVisible = false;
  if (resetView)
  {
    _hasCenter = false;
  }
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
  const bool wasGcj02 = sourceUsesGcj02();
  _source = source;
  // Cached tiles belong to the previous provider. In-flight replies do
  // too, but their keys carry the old source, so they simply land in a
  // cache nobody looks at - dropping the queue is enough.
  _tiles.clear();
  _failed.clear();
  _wanted.clear();
  _wantedKeys.clear();
  // Switching between WGS-84 and GCJ-02 providers moves every point.
  if (wasGcj02 != sourceUsesGcj02())
  {
    _projectedValid = false;
    if (_hasCenter)
    {
      const double lat = tileYToLat(_centerTile.y(), _zoom);
      const double lon = tileXToLon(_centerTile.x(), _zoom);
      double centreLat = lat;
      double centreLon = lon;
      if (wasGcj02)
      {
        gcj02ToWgs84(lat, lon, centreLat, centreLon);
      }
      else
      {
        wgs84ToGcj02(lat, lon, centreLat, centreLon);
      }
      _centerTile = QPointF(lonToTileX(centreLon, _zoom), latToTileY(centreLat, _zoom));
    }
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

  // Largest zoom at which the whole track still fits on screen. Fitting
  // stops at the provider's deepest level: the levels past it exist for
  // zooming in by hand, and starting there would only show a hovering
  // vehicle's few metres of track as a blur.
  int best = kMinZoom;
  for (int z = maxTileZoom(); z >= kMinZoom; --z)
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

void ULogMapWidget::touchTile(CachedTile& tile, int zoom) const
{
  tile.used = ++_tileClock + (zoom <= kPinnedZoom ? kPinBonus : 0);
  tile.frame = _tileFrame;
}

bool ULogMapWidget::cachedTile(int x, int y, int zoom, QPixmap* pixmap, QRectF* source) const
{
  const auto exact = _tiles.find(tileKey(x, y, zoom));
  if (exact != _tiles.end())
  {
    touchTile(*exact, zoom);
    *pixmap = exact->pixmap;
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
    const auto it = _tiles.find(tileKey(ancestorX, ancestorY, zoom - up));
    if (it == _tiles.end())
    {
      continue;
    }
    touchTile(*it, zoom - up);
    const double part = static_cast<double>(kTileSize) / factor;
    *source = QRectF((x - ancestorX * factor) * part, (y - ancestorY * factor) * part, part, part);
    *pixmap = it->pixmap;
    return true;
  }
  return false;
}

bool ULogMapWidget::tileBlocked(const QString& key) const
{
  const auto it = _failed.constFind(key);
  if (it == _failed.constEnd())
  {
    return false;
  }
  return it->permanent || QDateTime::currentMSecsSinceEpoch() < it->retryAtMs;
}

void ULogMapWidget::beginTileFrame()
{
  // Anything still queued belongs to the view as it was before this
  // paint; whatever is still wanted is about to be asked for again.
  _wanted.clear();
  _wantedKeys.clear();
  // Tiles marked with the previous frame are free to be evicted again;
  // what this frame draws with is about to be marked afresh.
  ++_tileFrame;
}

void ULogMapWidget::requestTile(int x, int y, int zoom, double priority)
{
  if (zoom < kMinZoom)
  {
    return;
  }
  // Past the provider's deepest level, ask for the tile that covers this
  // one at that level instead. cachedTile() then upscales it. Without this
  // an overzoomed view can only show whatever happened to be cached on the
  // way in, so zooming straight to the bottom left it grey.
  if (zoom > maxTileZoom())
  {
    const int shift = zoom - maxTileZoom();
    x >>= shift;
    y >>= shift;
    zoom = maxTileZoom();
  }
  const QString key = tileKey(x, y, zoom);
  if (_tiles.contains(key) || _pending.contains(key) || _wantedKeys.contains(key) || tileBlocked(key))
  {
    return;
  }
  const QString url = tileUrl(x, y, zoom);
  if (url.isEmpty())
  {
    return;
  }
  _wantedKeys.insert(key);
  _wanted.append(WantedTile{ key, url, priority });
}

void ULogMapWidget::pumpTileQueue()
{
  if (_wanted.isEmpty())
  {
    return;
  }
  // Worst-first, so the nearest tile is the cheap pop from the back.
  std::sort(_wanted.begin(), _wanted.end(),
            [](const WantedTile& a, const WantedTile& b) { return a.priority > b.priority; });

  // _pending is the only record of what is in flight, so the number of
  // free slots cannot drift out of step with reality.
  while (_pending.size() < kMaxInFlight && !_wanted.isEmpty())
  {
    const WantedTile tile = _wanted.takeLast();
    _wantedKeys.remove(tile.key);
    sendTileRequest(tile.key, tile.url);
  }
}

void ULogMapWidget::sendTileRequest(const QString& key, const QString& url)
{
  QNetworkRequest request{ QUrl(url) };
  // Tile servers reject requests without a browser-like User-Agent.
  request.setHeader(QNetworkRequest::UserAgentHeader, "Mozilla/5.0 Autopilot_Tools");
  request.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::NoLessSafeRedirectPolicy);
  request.setAttribute(QNetworkRequest::User, key);
  // Imagery for a given tile does not change from one session to the
  // next, so the disk cache is allowed to answer even once the response
  // has gone stale.
  request.setAttribute(QNetworkRequest::CacheLoadControlAttribute, QNetworkRequest::PreferCache);
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
  // A socket that hangs would otherwise hold one of the few request
  // slots for good, and the map would simply stop loading.
  request.setTransferTimeout(15000);
#endif

  _pending.insert(key);
  _network->get(request);
}

void ULogMapWidget::noteTileFailure(const QString& key, QNetworkReply* reply)
{
  TileFailure& failure = _failed[key];
  ++failure.attempts;

  // "This tile does not exist" is the only permanent answer. A 403 is how
  // both providers say "too many requests"; blacklisting those turned a
  // burst of throttling into a map that never came back.
  const QNetworkReply::NetworkError error = reply->error();
  if (error == QNetworkReply::ContentNotFoundError || error == QNetworkReply::ContentGoneError ||
      failure.attempts >= kMaxAttempts)
  {
    failure.permanent = true;
    return;
  }

  const int delay = std::min(kRetryMaxMs, kRetryBaseMs << (failure.attempts - 1));
  failure.retryAtMs = QDateTime::currentMSecsSinceEpoch() + delay;
  if (!_retryTimer->isActive() || _retryTimer->remainingTime() > delay)
  {
    _retryTimer->start(delay);
  }
}

void ULogMapWidget::insertTile(const QString& key, const QPixmap& pixmap, int zoom)
{
  CachedTile& entry = _tiles[key];
  entry.pixmap = pixmap;
  // It was asked for by the frame on screen, so it is protected until
  // that frame is replaced - otherwise a burst of arrivals can evict each
  // other before any of them is ever drawn.
  touchTile(entry, zoom);
  // The ground layer now shows something out of date; the track layer
  // does not care.
  ++_tileGeneration;
  evictTiles();
}

void ULogMapWidget::evictTiles()
{
  if (_tiles.size() <= kMaxCachedTiles)
  {
    return;
  }

  // Drop the least recently used in one batch rather than one per insert:
  // eviction by insertion order threw away the tiles currently on screen
  // (and the low-zoom ones the fallback stands on), so a busy view spent
  // its bandwidth refetching what it had just discarded.
  //
  // Whatever the frame on screen is drawing with is off limits entirely.
  // An LRU stamp only says a tile is the oldest of the ones held, not
  // that it is unused, so once a view wanted more tiles than the cache
  // held every arrival threw out a tile still being drawn - it came back
  // as a grey square, was refetched, and evicted something else in turn.
  // That loop is the flashing.
  QVector<quint64> stamps;
  stamps.reserve(_tiles.size());
  for (auto it = _tiles.constBegin(); it != _tiles.constEnd(); ++it)
  {
    if (it->frame != _tileFrame)
    {
      stamps.append(it->used);
    }
  }
  const int drop = std::min(static_cast<int>(_tiles.size()) - kEvictTo, static_cast<int>(stamps.size()));
  if (drop <= 0)
  {
    return;  // the whole cache is in use; it shrinks again on the next frame
  }
  std::nth_element(stamps.begin(), stamps.begin() + (drop - 1), stamps.end());
  const quint64 cutoff = stamps[drop - 1];

  for (auto it = _tiles.begin(); it != _tiles.end();)
  {
    if (it->frame != _tileFrame && it->used <= cutoff)
    {
      it = _tiles.erase(it);
    }
    else
    {
      ++it;
    }
  }
}

void ULogMapWidget::onTileFetched(QNetworkReply* reply)
{
  reply->deleteLater();
  const QString key = reply->request().attribute(QNetworkRequest::User).toString();
  _pending.remove(key);

  if (reply->error() != QNetworkReply::NoError)
  {
    noteTileFailure(key, reply);
    pumpTileQueue();
    return;
  }

  QPixmap pixmap;
  if (!pixmap.loadFromData(reply->readAll()))
  {
    noteTileFailure(key, reply);
    pumpTileQueue();
    return;
  }

  // key is "source/zoom/x/y". A reply that was already in the air when
  // the provider changed belongs to the old one, so it is dropped rather
  // than cached where nothing will ever look for it.
  if (key.section('/', 0, 0).toInt() != static_cast<int>(_source))
  {
    pumpTileQueue();
    return;
  }
  const int zoom = key.section('/', 1, 1).toInt();
  _failed.remove(key);
  insertTile(key, pixmap, zoom);

  // Keep the pipe full, and fold the repaint in with the rest of this
  // burst instead of repainting once per arriving tile.
  pumpTileQueue();
  scheduleRepaint();
}

void ULogMapWidget::resizeEvent(QResizeEvent* event)
{
  QWidget::resizeEvent(event);
  update();
}

void ULogMapWidget::setScaleBarVisible(bool visible)
{
  _showScaleBar = visible;
  update();
}

void ULogMapWidget::setEmptyMessage(const QString& text)
{
  _emptyMessage = text;
  update();
}

void ULogMapWidget::paintEvent(QPaintEvent*)
{
  QPainter painter(this);

  if (!_hasCenter)
  {
    painter.fillRect(rect(), QColor(0x20, 0x20, 0x20));
    painter.setPen(palette().color(QPalette::PlaceholderText));
    painter.drawText(rect(), Qt::AlignCenter, _track.isEmpty() ? _emptyMessage : QStringLiteral("Loading map..."));
    return;
  }

  // Two blits and a marker in the common case; the layers underneath are
  // only redrawn when what they show has actually changed.
  ensureGroundCache();
  painter.drawPixmap(0, 0, _groundCache);
  ensureTrackCache();
  painter.drawPixmap(0, 0, _trackCache);
  paintVehicle(painter);

  paintOffscreenHint(painter);
  paintCompass(painter);
  paintArea(painter);
  paintMission(painter);
  paintMeasure(painter);
  paintPickedPoint(painter);

  if (_showScaleBar)
  {
    const QPointF start(12, 29);
    constexpr double maxWidth = 108.0;
    double lat1, lon1, lat2, lon2;
    if (screenToMap(start, &lat1, &lon1) && screenToMap(start + QPointF(maxWidth, 0), &lat2, &lon2))
    {
      const double maxMetres = groundDistanceMetres(lat1, lon1, lat2, lon2);
      if (std::isfinite(maxMetres) && maxMetres > 0.0)
      {
        const double decade = std::pow(10.0, std::floor(std::log10(maxMetres)));
        const double multiple = maxMetres / decade;
        const double metres = (multiple >= 5.0 ? 5.0 : (multiple >= 2.0 ? 2.0 : 1.0)) * decade;
        const double endX = start.x() + maxWidth * metres / maxMetres;
        const QString label = metres >= 1000.0 ? QString("%1 km").arg(metres / 1000.0)
                                               : QString("%1 m").arg(metres);
        painter.save();
        painter.fillRect(QRectF(7, 7, std::max(endX, 16.0 + painter.fontMetrics().horizontalAdvance(label)), 28),
                         QColor(13, 23, 27, 215));
        painter.setPen(QPen(Qt::white, 1.5));
        painter.drawText(QPointF(start.x(), 21), label);
        painter.drawLine(start, QPointF(endX, start.y()));
        painter.drawLine(start, start - QPointF(0, 5));
        painter.drawLine(QPointF(endX, start.y()), QPointF(endX, start.y() - 5));
        painter.restore();
      }
    }
  }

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
  if (_pointInfoMode)
  {
    info += _hasPickedPoint ? "  |  coordinates: double-click copies, right-click clears, Esc leaves"
                            : "  |  coordinates: click a point on the map or on the track";
  }
  if (_measureMode)
  {
    if (_measurePoints.isEmpty())
    {
      info += "  |  measure: click to start";
    }
    else if (_measureFinished)
    {
      info += "  |  measure: click to start a new one, Esc clears";
    }
    else
    {
      info += "  |  measure: double-click to finish, right-click undoes";
    }
  }
  const QRect strip(0, height() - 18, width(), 18);
  painter.fillRect(strip, QColor(0, 0, 0, 130));
  painter.setPen(Qt::white);
  painter.drawText(strip.adjusted(6, 0, -6, 0), Qt::AlignVCenter | Qt::AlignLeft, info);
}

ULogMapWidget::ViewKey ULogMapWidget::currentViewKey() const
{
  ViewKey key;
  key.zoom = _zoom;
  key.centreX = _centerTile.x();
  key.centreY = _centerTile.y();
  key.width = width();
  key.height = height();
  key.mode = static_cast<int>(_viewMode);
  key.source = static_cast<int>(_source);
  key.tilt = (_viewMode == Tilted3D) ? _tiltDeg : 0.0;
  key.bearing = (_viewMode == Tilted3D) ? _bearingDeg : 0.0;
  key.altScale = (_viewMode == Tilted3D) ? _altScale : 0.0;
  key.track = _trackGeneration;
  return key;
}

void ULogMapWidget::invalidateCaches()
{
  _groundCacheValid = false;
  _trackCacheValid = false;
}

namespace
{
// Backing store for one layer, at the screen's real pixel density.
void resizeLayer(QPixmap& layer, const QSize& logical, qreal ratio)
{
  const QSize physical = (QSizeF(logical) * ratio).toSize();
  if (layer.size() != physical)
  {
    layer = QPixmap(physical);
  }
  layer.setDevicePixelRatio(ratio);
}
}  // namespace

void ULogMapWidget::ensureGroundCache()
{
  if (width() <= 0 || height() <= 0)
  {
    return;
  }
  const ViewKey key = currentViewKey();
  const qreal ratio = devicePixelRatioF();
  if (_groundCacheValid && _groundKey == key && _groundTileGeneration == _tileGeneration &&
      qFuzzyCompare(_groundCache.devicePixelRatio(), ratio))
  {
    return;
  }

  resizeLayer(_groundCache, size(), ratio);
  _groundCache.fill(QColor(0x20, 0x20, 0x20));

  QPainter painter(&_groundCache);
  // The queue is rebuilt from what this layer wants; nothing else asks
  // for tiles, so it must not be cleared on repaints that skip it.
  beginTileFrame();
  if (_viewMode == Tilted3D)
  {
    paintGround3D(painter);
  }
  else
  {
    paintGroundFlat(painter);
  }
  // Everything the layer wants is known now, so the nearest tiles go out
  // first and the rest waits behind them instead of all at once.
  pumpTileQueue();

  _groundKey = key;
  _groundTileGeneration = _tileGeneration;
  _groundCacheValid = true;
}

void ULogMapWidget::ensureTrackCache()
{
  if (width() <= 0 || height() <= 0)
  {
    return;
  }
  const ViewKey key = currentViewKey();
  const qreal ratio = devicePixelRatioF();
  if (_trackCacheValid && _trackKey == key && qFuzzyCompare(_trackCache.devicePixelRatio(), ratio))
  {
    return;
  }

  resizeLayer(_trackCache, size(), ratio);
  _trackCache.fill(Qt::transparent);

  if (!_track.isEmpty())
  {
    QPainter painter(&_trackCache);
    painter.setRenderHint(QPainter::Antialiasing, true);
    if (_viewMode == Tilted3D)
    {
      paintTrack3D(painter, camera3D());
    }
    else
    {
      paintTrackFlat(painter);
    }
  }

  _trackKey = key;
  _trackCacheValid = true;
}

void ULogMapWidget::paintGroundFlat(QPainter& painter)
{
  // Past the provider's deepest level the tiles on screen are blown-up
  // ancestors; smoothing makes that read as a soft image rather than as
  // ranks of hard squares. At 1:1 it costs nothing - the blit is not
  // scaled at all.
  painter.setRenderHint(QPainter::SmoothPixmapTransform, true);
  const double scale = std::pow(2.0, _zoom);
  const QPointF centrePix(_centerTile.x() * kTileSize, _centerTile.y() * kTileSize);
  const QPointF origin(width() / 2.0 - centrePix.x(), height() / 2.0 - centrePix.y());

  // Tiles covering the viewport.
  const int firstX = static_cast<int>(std::floor(-origin.x() / kTileSize));
  const int firstY = static_cast<int>(std::floor(-origin.y() / kTileSize));
  const int lastX = static_cast<int>(std::floor((width() - origin.x()) / kTileSize));
  const int lastY = static_cast<int>(std::floor((height() - origin.y()) / kTileSize));
  const int maxIndex = static_cast<int>(scale) - 1;
  const QPointF screenCentre(width() / 2.0, height() / 2.0);

  for (int ty = firstY; ty <= lastY; ++ty)
  {
    if (ty < 0 || ty > maxIndex)
    {
      continue;  // past the poles
    }
    for (int tx = firstX; tx <= lastX; ++tx)
    {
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
      // Tiles under the middle of the view matter most; the edges can
      // wait a moment.
      const QPointF offset = dest.center() - screenCentre;
      requestTile(wrappedX, ty, _zoom, std::hypot(offset.x(), offset.y()));
    }
  }

  // A blurry backdrop three levels down covers the whole viewport in a
  // handful of tiles. It is what cachedTile() falls back to, so the view
  // still shows something after a zoom jump or a cache turnover instead
  // of going to grey squares.
  const int backdropZoom = std::max(kMinZoom, _zoom - 3);
  if (backdropZoom < _zoom)
  {
    const int shift = _zoom - backdropZoom;
    const int backdropMax = (maxIndex + 1) >> shift;
    for (int ty = (firstY >> shift); ty <= (lastY >> shift); ++ty)
    {
      if (ty < 0 || ty >= backdropMax)
      {
        continue;
      }
      for (int tx = (firstX >> shift); tx <= (lastX >> shift); ++tx)
      {
        int wrappedX = tx % backdropMax;
        if (wrappedX < 0)
        {
          wrappedX += backdropMax;
        }
        requestTile(wrappedX, ty, backdropZoom, -1.0);  // ahead of the detail
      }
    }
  }

}

void ULogMapWidget::paintTrackFlat(QPainter& painter)
{
  if (!_projectedValid)
  {
    rebuildProjectedTrack();
  }

  const QPointF origin(width() / 2.0 - _centerTile.x() * kTileSize, height() / 2.0 - _centerTile.y() * kTileSize);
  QPolygonF path;
  path.reserve(_projected.size());
  for (const QPointF& p : _projected)
  {
    path.append(QPointF(origin.x() + p.x() * kTileSize, origin.y() + p.y() * kTileSize));
  }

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

// Replay marker: drawn straight onto the widget every frame, so following
// a replay costs two blits and this, rather than a full redraw.
void ULogMapWidget::paintVehicle(QPainter& painter)
{
  if (!_vehicleVisible)
  {
    return;
  }

  const QPointF tile = projected(_vehicle, _zoom);
  if (_viewMode != Tilted3D)
  {
    const QPointF origin(width() / 2.0 - _centerTile.x() * kTileSize, height() / 2.0 - _centerTile.y() * kTileSize);
    paintVehicleIcon(painter, QPointF(origin.x() + tile.x() * kTileSize, origin.y() + tile.y() * kTileSize),
                     _vehicleYawDeg);
    return;
  }

  // Tilted, the marker floats at its altitude over its own shadow.
  const Camera3D camera = camera3D();
  const double x = (tile.x() - _centerTile.x()) * kTileSize;
  const double y = (_centerTile.y() - tile.y()) * kTileSize;
  const double perMetre = metresToPixels(_vehicle.lat) * _altScale;
  const double z = std::max(0.0, _vehicle.altMeters - _altMin) * perMetre;

  double airDepth = 0.0;
  double groundDepth = 0.0;
  const QPointF air = camera.project(x, y, z, &airDepth);
  const QPointF ground = camera.project(x, y, 0.0, &groundDepth);
  if (airDepth <= camera.distance * 0.05 || groundDepth <= camera.distance * 0.05)
  {
    return;
  }

  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(0, 0, 0, 90));
  painter.drawEllipse(ground, _vehicleIconSize * 0.28, _vehicleIconSize * 0.28 * std::cos(_tiltDeg * kPi / 180.0));
  painter.setPen(QPen(QColor(0xff, 0xff, 0xff, 120), 1.0, Qt::DashLine));
  painter.drawLine(ground, air);
  // The icon stays screen-facing (a flat sprite); only its heading is
  // corrected for the map's bearing.
  paintVehicleIcon(painter, air, _vehicleYawDeg - _bearingDeg);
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

void ULogMapWidget::paintGround3D(QPainter& painter)
{
  const Camera3D camera = camera3D();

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

  paintGroundTiles(painter, camera, minX, maxX, minY, maxY);
}

void ULogMapWidget::paintGroundTiles(QPainter& painter, const Camera3D& camera, double minX, double maxX, double minY,
                                     double maxY)
{
  painter.setRenderHint(QPainter::SmoothPixmapTransform, true);
  painter.setRenderHint(QPainter::Antialiasing, false);

  const QRectF viewport(rect());
  QPolygonF sourceQuad;
  sourceQuad << QPointF(0, 0) << QPointF(kTileSize, 0) << QPointF(kTileSize, kTileSize) << QPointF(0, kTileSize);

  // Levels of detail. Tilted, most of the screen is ground seen almost
  // edge-on: at one zoom for the whole plane that far half cost hundreds
  // of tile fetches to fill a few dozen pixels, which is what starved
  // the near ground of both bandwidth and cache. Each level up covers
  // four times the ground per tile, so the distance is drawn coarse.
  constexpr int kLodLevels = 4;
  // A tile projecting to less than this many pixels is better served
  // from one level coarser.
  constexpr double kMinQuadArea = kTileSize * kTileSize / 6.0;
  constexpr int kMaxQuadsPerLevel = 220;

  const int coarsest = std::min(kLodLevels - 1, std::max(0, _zoom - kMinZoom));
  const QPointF screenCentre = camera.screenCentre;

  for (int level = coarsest; level >= 0; --level)
  {
    const int zoom = _zoom - level;
    const int scale = 1 << level;
    const double tileWorld = static_cast<double>(kTileSize) * scale;
    const double centreX = _centerTile.x() / scale;
    const double centreY = _centerTile.y() / scale;
    const int maxIndex = (1 << zoom) - 1;

    const int firstX = static_cast<int>(std::floor(centreX + minX / tileWorld));
    const int lastX = static_cast<int>(std::floor(centreX + maxX / tileWorld));
    // World Y is north, tile Y grows south, so the ranges swap.
    const int firstY = static_cast<int>(std::floor(centreY - maxY / tileWorld));
    const int lastY = static_cast<int>(std::floor(centreY - minY / tileWorld));

    int atThisLevel = 0;
    for (int ty = firstY; ty <= lastY && atThisLevel < kMaxQuadsPerLevel; ++ty)
    {
      if (ty < 0 || ty > maxIndex)
      {
        continue;  // past the poles
      }
      for (int tx = firstX; tx <= lastX && atThisLevel < kMaxQuadsPerLevel; ++tx)
      {
        int wrappedX = tx % (maxIndex + 1);
        if (wrappedX < 0)
        {
          wrappedX += maxIndex + 1;
        }

        // Tile corners on the ground plane, in world units.
        const double x0 = (tx - centreX) * tileWorld;
        const double x1 = x0 + tileWorld;
        const double y0 = (centreY - ty) * tileWorld;
        const double y1 = y0 - tileWorld;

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
        if (!visible || !quad.boundingRect().intersects(viewport))
        {
          continue;
        }

        // Shoelace area of the projected quad - how much screen this tile
        // is actually worth.
        double area = 0.0;
        for (int i = 0; i < 4; ++i)
        {
          const QPointF& a = quad[i];
          const QPointF& b = quad[(i + 1) % 4];
          area += a.x() * b.y() - b.x() * a.y();
        }
        area = std::abs(area) / 2.0;
        if (level != coarsest && area < kMinQuadArea)
        {
          continue;  // too far away to be worth this much detail
        }
        // ...and near enough that the next finer level covers it in full
        // detail is not worth drawing, or fetching, here either. Without
        // this every level redrew the whole near ground, so a single
        // tilted frame wanted about four times the tiles it had any use
        // for - and a working set that large is what overran the cache in
        // the first place. The coarsest level is exempt: it is the one
        // layer that has to leave no holes.
        if (level != coarsest && level > 0 && area > kMinQuadArea * 4.0)
        {
          continue;
        }

        const QPointF offset = quad.boundingRect().center() - screenCentre;
        // Coarse levels first: they are few, and they are what puts
        // imagery on the whole screen while the detail arrives.
        requestTile(wrappedX, ty, zoom, std::hypot(offset.x(), offset.y()) - level * 100000.0);

        QPixmap pixmap;
        QRectF source;
        if (level == coarsest)
        {
          // The bottom layer has to cover everything, blurry ancestor or
          // plain fill - anything left uncovered here is a hole in the map.
          if (!cachedTile(wrappedX, ty, zoom, &pixmap, &source))
          {
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(0x2b, 0x2b, 0x2b));
            painter.drawPolygon(quad);
            ++atThisLevel;
            continue;
          }
        }
        else
        {
          // Finer levels only sharpen what is already drawn underneath,
          // so a tile that has not arrived is simply left alone.
          const auto it = _tiles.find(tileKey(wrappedX, ty, zoom));
          if (it == _tiles.end())
          {
            continue;
          }
          touchTile(*it, zoom);
          pixmap = it->pixmap;
          source = QRectF(0, 0, kTileSize, kTileSize);
        }

        QTransform transform;
        if (!QTransform::quadToQuad(sourceQuad, expandQuad(quad, 0.6), transform))
        {
          continue;
        }
        painter.save();
        painter.setTransform(transform, /*combine=*/true);
        painter.drawPixmap(QRectF(0, 0, kTileSize, kTileSize), pixmap, source);
        painter.restore();
        ++atThisLevel;
      }
    }
  }
}

void ULogMapWidget::paintTrack3D(QPainter& painter, const Camera3D& camera)
{
  if (_track.isEmpty())
  {
    return;
  }
  if (!_projectedValid)
  {
    rebuildProjectedTrack();
  }

  const double perMetre = metresToPixels(_track.first().lat) * _altScale;
  const double altSpan = std::max(1.0, _altMax - _altMin);
  const int count = static_cast<int>(_projected.size());

  QVector<QPointF> air(count);
  QVector<QPointF> ground(count);
  QVector<bool> ok(count, false);
  for (int i = 0; i < count; ++i)
  {
    const double x = (_projected[i].x() - _centerTile.x()) * kTileSize;
    const double y = (_centerTile.y() - _projected[i].y()) * kTileSize;
    const double z = (_projectedAlt[i] - _altMin) * perMetre;
    double airDepth = 0.0;
    double groundDepth = 0.0;
    air[i] = camera.project(x, y, z, &airDepth);
    ground[i] = camera.project(x, y, 0.0, &groundDepth);
    ok[i] = airDepth > camera.distance * 0.05 && groundDepth > camera.distance * 0.05;
  }

  // Contiguous visible runs are drawn as polylines rather than segment by
  // segment: a long flight is tens of thousands of QPainter calls
  // otherwise, and that alone can outlast the frame.
  const auto drawRuns = [&](const QVector<QPointF>& points) {
    QPolygonF run;
    for (int i = 0; i < points.size(); ++i)
    {
      if (ok[i])
      {
        run << points[i];
        continue;
      }
      if (run.size() > 1)
      {
        painter.drawPolyline(run);
      }
      run.clear();
    }
    if (run.size() > 1)
    {
      painter.drawPolyline(run);
    }
  };

  // Ground shadow first, then the drop lines, then the path itself.
  painter.setPen(QPen(QColor(0, 0, 0, 110), 2.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  drawRuns(ground);

  // Every ~2 s of flight is enough to read the profile without turning
  // the view into a solid curtain.
  const int postStep = std::max(1, count / 120);
  painter.setPen(QPen(QColor(0xff, 0xff, 0xff, 45), 1.0));
  for (int i = 0; i < count; i += postStep)
  {
    if (ok[i])
    {
      painter.drawLine(ground[i], air[i]);
    }
  }

  // Casing in one pass, then the altitude ramp in bands: quantising the
  // colour lets consecutive segments share a pen instead of setting a new
  // one for every point.
  painter.setPen(QPen(QColor(0, 0, 0, 140), 4.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  drawRuns(air);

  constexpr int kColourBands = 24;
  QPolygonF band;
  int bandIndex = -1;
  for (int i = 0; i < count; ++i)
  {
    const double fraction = (_projectedAlt[i] - _altMin) / altSpan;
    const int index = std::max(0, std::min(kColourBands - 1, static_cast<int>(fraction * kColourBands)));
    const bool broken = !ok[i] || (bandIndex >= 0 && index != bandIndex);
    if (broken && band.size() > 1)
    {
      painter.drawPolyline(band);
    }
    if (!ok[i])
    {
      band.clear();
      bandIndex = -1;
      continue;
    }
    if (broken)
    {
      // Carry the joint over, or the ramp shows gaps at every change.
      const QPointF joint = band.isEmpty() ? air[i] : band.last();
      band.clear();
      band << joint;
    }
    if (index != bandIndex)
    {
      painter.setPen(QPen(altitudeColour((index + 0.5) / kColourBands), 2.5, Qt::SolidLine, Qt::RoundCap,
                          Qt::RoundJoin));
      bandIndex = index;
    }
    band << air[i];
  }
  if (band.size() > 1)
  {
    painter.drawPolyline(band);
  }

  if (count > 0 && ok.first() && ok.last())
  {
    painter.setPen(QPen(Qt::black, 1.5));
    painter.setBrush(QColor(0x2e, 0xb8, 0x2e));
    painter.drawEllipse(air.first(), 5.0, 5.0);
    painter.setBrush(QColor(0xc9, 0x2b, 0x2b));
    painter.drawEllipse(air.last(), 5.0, 5.0);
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
  const double tilt = std::clamp(degrees, 0.0, 70.0);
  if (tilt == _tiltDeg)
  {
    return;
  }
  _tiltDeg = tilt;
  emit tiltChanged(_tiltDeg);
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

  // A press on a mission marker drags that waypoint, whether or not the
  // "add waypoint" tool is on - a plan on screen is meant to be adjusted,
  // and needing a mode for it is the kind of thing that reads as the
  // markers being stuck. Anywhere else still pans.
  if (event->button() == Qt::LeftButton && !_missionPoints.isEmpty() && _hasCenter)
  {
    const int index = missionPointAt(QPointF(event->pos()));
    if (index >= 0)
    {
      _draggedMissionPoint = index;
      setCursor(Qt::ClosedHandCursor);
      return;
    }
  }

  if (event->button() == Qt::LeftButton && _hasCenter)
  {
    _panning = true;
    _panStart = event->pos();
    _panCenterStart = _centerTile;
    setCursor(Qt::ClosedHandCursor);
  }
  else if (event->button() == Qt::RightButton && _hasCenter)
  {
    // The press position is kept either way: a right *drag* orbits the 3D
    // camera, while a right *click* undoes the last measured point, and
    // which one it was is only known on release.
    _orbitStart = event->pos();
    if (_viewMode == Tilted3D)
    {
      _orbiting = true;
      _orbitTiltStart = _tiltDeg;
      _orbitBearingStart = _bearingDeg;
      setCursor(Qt::SizeAllCursor);
    }
  }
}

void ULogMapWidget::mouseMoveEvent(QMouseEvent* event)
{
  if (_measureMode)
  {
    // The leg from the last point to the cursor follows the mouse, so the
    // next click's length is readable before it is made.
    _measureCursor = event->pos();
    _measureCursorValid = true;
    // Only the leg that follows the cursor has to be redrawn, so a
    // finished measurement costs nothing to move the mouse over.
    if (!_measurePoints.isEmpty() && !_measureFinished)
    {
      update();
    }
  }

  if (!_panning && !_orbiting && _draggedMissionPoint < 0)
  {
    // Signpost the compass as something you can click.
    if (_viewMode == Tilted3D && compassRect().contains(event->pos()))
    {
      setCursor(Qt::PointingHandCursor);
    }
    // Same for a waypoint marker: an open hand is what says "this can be
    // picked up", and without it dragging is not discoverable at all.
    else if (!_missionPoints.isEmpty() && missionPointAt(QPointF(event->pos())) >= 0)
    {
      setCursor(Qt::OpenHandCursor);
    }
    else if (_measureMode || _pointInfoMode || _missionEditMode || _areaEditMode)
    {
      setCursor(Qt::CrossCursor);
    }
    else
    {
      unsetCursor();
    }
  }

  if (_draggedMissionPoint >= 0)
  {
    double lat = 0.0;
    double lon = 0.0;
    if (screenToMap(QPointF(event->pos()), &lat, &lon))
    {
      _missionPoints[_draggedMissionPoint].lat = lat;
      _missionPoints[_draggedMissionPoint].lon = lon;
      if (sourceUsesGcj02())
      {
        double wgsLat = lat;
        double wgsLon = lon;
        gcj02ToWgs84(lat, lon, wgsLat, wgsLon);
        _missionPoints[_draggedMissionPoint].lat = wgsLat;
        _missionPoints[_draggedMissionPoint].lon = wgsLon;
      }
      update();
    }
    return;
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
  // A press that did not move is a click, not a drag - which is what lets
  // the measure tool share the left button with panning.
  constexpr int kClickSlop = 4;

  if (event->button() == Qt::LeftButton && _draggedMissionPoint >= 0)
  {
    const int index = _draggedMissionPoint;
    _draggedMissionPoint = -1;
    // Back to whatever the active tool wants, rather than assuming one is
    // on - a drag can now start with no tool at all.
    if (_measureMode || _pointInfoMode || _missionEditMode || _areaEditMode)
    {
      setCursor(Qt::CrossCursor);
    }
    else
    {
      unsetCursor();
    }
    emit missionPointMoved(index, _missionPoints[index].lat, _missionPoints[index].lon);
    return;
  }

  if (event->button() == Qt::LeftButton && _panning)
  {
    _panning = false;
    const bool click = (event->pos() - _panStart).manhattanLength() <= kClickSlop;
    if (_measureMode || _pointInfoMode || _missionEditMode || _areaEditMode)
    {
      setCursor(Qt::CrossCursor);
    }
    else
    {
      unsetCursor();
    }
    if (click && _measureMode)
    {
      addMeasurePoint(QPointF(event->pos()));
    }
    else if (click && _pointInfoMode)
    {
      pickPointAt(QPointF(event->pos()));
    }
    else if (click && _areaEditMode)
    {
      double lat = 0.0;
      double lon = 0.0;
      if (screenToMap(QPointF(event->pos()), &lat, &lon))
      {
        if (sourceUsesGcj02())
        {
          double wgsLat = lat;
          double wgsLon = lon;
          gcj02ToWgs84(lat, lon, wgsLat, wgsLon);
          lat = wgsLat;
          lon = wgsLon;
        }
        _areaPoints.append(ULogMapMissionPoint{ lat, lon, 0.0, QString() });
        emit areaChanged();
        update();
      }
    }
    else if (click && _missionEditMode)
    {
      double lat = 0.0;
      double lon = 0.0;
      if (screenToMap(QPointF(event->pos()), &lat, &lon))
      {
        // Handed over in WGS-84, whatever datum the tiles are in.
        if (sourceUsesGcj02())
        {
          double wgsLat = lat;
          double wgsLon = lon;
          gcj02ToWgs84(lat, lon, wgsLat, wgsLon);
          lat = wgsLat;
          lon = wgsLon;
        }
        emit missionPointRequested(lat, lon);
      }
    }
  }
  else if (event->button() == Qt::RightButton)
  {
    const bool click = (event->pos() - _orbitStart).manhattanLength() <= kClickSlop;
    if (_orbiting)
    {
      _orbiting = false;
      unsetCursor();
    }
    if (click && _measureMode)
    {
      undoMeasurePoint();
    }
    else if (click && _pointInfoMode)
    {
      clearPickedPoint();
    }
    else if (click && _areaEditMode && !_areaPoints.isEmpty())
    {
      // Right click takes the last corner back off, as it undoes a
      // measure point.
      _areaPoints.removeLast();
      emit areaChanged();
      update();
    }
  }
}

void ULogMapWidget::mouseDoubleClickEvent(QMouseEvent* event)
{
  // Double click ends the measurement. The result is left on the map to
  // read; it is the cursor leg and any further points that stop, not the
  // measurement itself - clearing is what Esc and the toolbar button do.
  //
  // The first half of the double click already landed as a click and put a
  // point down at the same place as the one before it, so that duplicate
  // comes back off first; a two-point distance keeps both of its ends.
  if (_measureMode && event->button() == Qt::LeftButton)
  {
    if (_measurePoints.size() >= 2)
    {
      QPointF lastScreen;
      QPointF previousScreen;
      if (mapToScreen(_measurePoints.last().lat, _measurePoints.last().lon, &lastScreen) &&
          mapToScreen(_measurePoints[_measurePoints.size() - 2].lat, _measurePoints[_measurePoints.size() - 2].lon,
                      &previousScreen) &&
          (lastScreen - QPointF(event->pos())).manhattanLength() <= 4.0 &&
          (lastScreen - previousScreen).manhattanLength() <= 4.0)
      {
        _measurePoints.removeLast();
      }
    }
    _measureFinished = true;
    emit measurementChanged(measureSummary());
    update();
    return;
  }

  // Coordinates are read off the map to be used somewhere else, so the
  // obvious gesture puts them on the clipboard rather than needing them
  // typed back in by hand.
  if (_pointInfoMode && event->button() == Qt::LeftButton && _hasPickedPoint)
  {
    double lat = _pickedLat;
    double lon = _pickedLon;
    if (sourceUsesGcj02())
    {
      gcj02ToWgs84(_pickedLat, _pickedLon, lat, lon);
    }
    QGuiApplication::clipboard()->setText(QString("%1, %2").arg(lat, 0, 'f', 7).arg(lon, 0, 'f', 7));
    // Briefly say so: a copy that leaves no trace looks like nothing
    // happened.
    _showCopiedNotice = true;
    QTimer::singleShot(1500, this, [this]() {
      _showCopiedNotice = false;
      update();
    });
    update();
    return;
  }
  QWidget::mouseDoubleClickEvent(event);
}

void ULogMapWidget::keyPressEvent(QKeyEvent* event)
{
  if (_measureMode && event->key() == Qt::Key_Escape)
  {
    setMeasureMode(false);
    emit measureModeChanged(false);
    return;
  }
  if (_measureMode && (event->key() == Qt::Key_Backspace || event->key() == Qt::Key_Delete))
  {
    undoMeasurePoint();
    return;
  }
  if (_pointInfoMode && event->key() == Qt::Key_Escape)
  {
    setPointInfoMode(false);
    emit pointInfoModeChanged(false);
    return;
  }
  if (_missionEditMode && event->key() == Qt::Key_Escape)
  {
    setMissionEditMode(false);
    emit missionEditModeChanged(false);
    return;
  }
  if (_areaEditMode && event->key() == Qt::Key_Escape)
  {
    setAreaEditMode(false);
    emit areaEditModeChanged(false);
    return;
  }
  QWidget::keyPressEvent(event);
}

void ULogMapWidget::leaveEvent(QEvent* event)
{
  // Without this the rubber-band leg would be left pointing at wherever
  // the cursor happened to leave the widget.
  if (_measureCursorValid)
  {
    _measureCursorValid = false;
    update();
  }
  QWidget::leaveEvent(event);
}

// ---------------------------------------------------------------------
// Measure tool
// ---------------------------------------------------------------------

namespace
{
// Metres per degree of latitude and of longitude at a given latitude, from
// the usual series expansion of the WGS-84 meridian and parallel arcs.
void metresPerDegree(double lat, double* perLat, double* perLon)
{
  const double p = lat * kPi / 180.0;
  *perLat = 111132.92 - 559.82 * std::cos(2 * p) + 1.175 * std::cos(4 * p) - 0.0023 * std::cos(6 * p);
  *perLon = 111412.84 * std::cos(p) - 93.5 * std::cos(3 * p) + 0.118 * std::cos(5 * p);
}

// Distance between two fixes, on the tangent plane at the leg's midpoint.
// The obvious haversine would be a sphere of some average radius, which
// reads ~0.4% long at mid latitudes and, worse, would not agree with the
// area below - a 100 m square would come out with 400.5 m of perimeter
// around 10000 m^2. Flattening the leg instead costs (d/R)^2/24 in
// relative error: a millimetre over a kilometre.
double groundDistanceMetres(double lat1, double lon1, double lat2, double lon2)
{
  double perLat = 0.0;
  double perLon = 0.0;
  metresPerDegree((lat1 + lat2) / 2.0, &perLat, &perLon);
  const double dy = (lat2 - lat1) * perLat;
  const double dx = (lon2 - lon1) * perLon;
  return std::sqrt(dx * dx + dy * dy);
}

QString formatDistance(double metres)
{
  if (metres < 1000.0)
  {
    return QString::number(metres, 'f', metres < 100.0 ? 2 : 1) + " m";
  }
  return QString::number(metres / 1000.0, 'f', 3) + " km";
}

QString formatArea(double squareMetres)
{
  const QChar squared(ushort(0x00B2));
  if (squareMetres < 10000.0)
  {
    return QString::number(squareMetres, 'f', 1) + " m" + squared;
  }
  if (squareMetres < 1000000.0)
  {
    // Hectares: the unit a survey or spray area is normally quoted in.
    return QString::number(squareMetres / 10000.0, 'f', 3) + " ha";
  }
  return QString::number(squareMetres / 1000000.0, 'f', 4) + " km" + squared;
}

// Text on a dark slab, matching the map's other overlays. `anchor` is the
// top-left unless the chip would run off `bounds`, in which case it is
// nudged back inside.
void drawChip(QPainter& painter, const QPointF& anchor, const QString& text, const QRect& bounds, bool centred)
{
  const QFontMetrics fm(painter.font());
  const int padX = 5;
  const int padY = 3;
  QRectF box(0, 0, fm.horizontalAdvance(text) + 2 * padX, fm.height() + 2 * padY);
  box.moveTo(centred ? anchor.x() - box.width() / 2.0 : anchor.x(), anchor.y());
  if (box.right() > bounds.right() - 2)
  {
    box.moveRight(bounds.right() - 2);
  }
  if (box.left() < bounds.left() + 2)
  {
    box.moveLeft(bounds.left() + 2);
  }
  if (box.bottom() > bounds.bottom() - 2)
  {
    box.moveBottom(bounds.bottom() - 2);
  }
  if (box.top() < bounds.top() + 2)
  {
    box.moveTop(bounds.top() + 2);
  }

  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(18, 20, 26, 210));
  painter.drawRoundedRect(box, 4, 4);
  painter.setPen(QColor(0xe6, 0xe9, 0xef));
  painter.drawText(box, Qt::AlignCenter, text);
}
}  // namespace

bool ULogMapWidget::screenToMap(const QPointF& screen, double* lat, double* lon) const
{
  if (!_hasCenter)
  {
    return false;
  }
  QPointF tile;
  if (_viewMode == Tilted3D)
  {
    QPointF world;
    if (!camera3D().groundAt(screen, &world))
    {
      return false;
    }
    // World Y is north; tile Y grows south.
    tile = _centerTile + QPointF(world.x() / kTileSize, -world.y() / kTileSize);
  }
  else
  {
    const QPointF origin(width() / 2.0 - _centerTile.x() * kTileSize, height() / 2.0 - _centerTile.y() * kTileSize);
    tile = QPointF((screen.x() - origin.x()) / kTileSize, (screen.y() - origin.y()) / kTileSize);
  }
  *lon = tileXToLon(tile.x(), _zoom);
  *lat = tileYToLat(tile.y(), _zoom);
  return std::isfinite(*lat) && std::isfinite(*lon);
}

bool ULogMapWidget::mapToScreen(double lat, double lon, QPointF* screen) const
{
  if (!_hasCenter)
  {
    return false;
  }
  const QPointF tile(lonToTileX(lon, _zoom), latToTileY(lat, _zoom));
  if (_viewMode == Tilted3D)
  {
    const Camera3D camera = camera3D();
    double depth = 0.0;
    const QPointF projectedPoint = camera.project((tile.x() - _centerTile.x()) * kTileSize,
                                                  (_centerTile.y() - tile.y()) * kTileSize, 0.0, &depth);
    if (depth <= camera.distance * 0.05)
    {
      return false;  // behind the camera or over the horizon
    }
    *screen = projectedPoint;
    return true;
  }
  const QPointF origin(width() / 2.0 - _centerTile.x() * kTileSize, height() / 2.0 - _centerTile.y() * kTileSize);
  *screen = QPointF(origin.x() + tile.x() * kTileSize, origin.y() + tile.y() * kTileSize);
  return true;
}

bool ULogMapWidget::mapToScreenAtAltitude(double lat, double lon, double altMeters, QPointF* screen,
                                          QPointF* ground) const
{
  if (!mapToScreen(lat, lon, ground))
  {
    return false;
  }
  if (_viewMode != Tilted3D)
  {
    *screen = *ground;
    return true;
  }

  // Same lift the replay marker gets: metres to pixels at this latitude,
  // times the exaggeration, measured from the view's ground datum.
  const QPointF tile(lonToTileX(lon, _zoom), latToTileY(lat, _zoom));
  const Camera3D camera = camera3D();
  const double x = (tile.x() - _centerTile.x()) * kTileSize;
  const double y = (_centerTile.y() - tile.y()) * kTileSize;
  const double z = std::max(0.0, altMeters - _altMin) * metresToPixels(lat) * _altScale;

  double depth = 0.0;
  const QPointF air = camera.project(x, y, z, &depth);
  if (depth <= camera.distance * 0.05)
  {
    return false;
  }
  *screen = air;
  return true;
}

void ULogMapWidget::setMeasureMode(bool on)
{
  if (_measureMode == on)
  {
    return;
  }
  _measureMode = on;
  if (on)
  {
    // One tool owns the left click at a time - including the mission and
    // area tools, which a window that offers all four (the vehicle UI)
    // would otherwise leave switched on underneath this one.
    if (_pointInfoMode)
    {
      setPointInfoMode(false);
      emit pointInfoModeChanged(false);
    }
    if (_missionEditMode)
    {
      setMissionEditMode(false);
      emit missionEditModeChanged(false);
    }
    if (_areaEditMode)
    {
      setAreaEditMode(false);
      emit areaEditModeChanged(false);
    }
  }
  if (!on)
  {
    // Leaving the tool takes the measurement with it; keeping a stale
    // path on the map only gets in the way of reading the track.
    _measurePoints.clear();
    _measureFinished = false;
    _measureCursorValid = false;
    emit measurementChanged(QString());
    unsetCursor();
  }
  else
  {
    setCursor(Qt::CrossCursor);
  }
  update();
}

void ULogMapWidget::clearMeasurement()
{
  if (_measurePoints.isEmpty())
  {
    return;
  }
  _measurePoints.clear();
  _measureFinished = false;
  emit measurementChanged(QString());
  update();
}

void ULogMapWidget::addMeasurePoint(const QPointF& screen)
{
  double lat = 0.0;
  double lon = 0.0;
  if (!screenToMap(screen, &lat, &lon))
  {
    return;  // clicked past the horizon - there is no ground there
  }
  // Clicking after a measurement was finished starts the next one rather
  // than growing the old one, which is what makes measuring several things
  // in a row a click each instead of a trip back to the toolbar.
  if (_measureFinished)
  {
    _measurePoints.clear();
    _measureFinished = false;
  }
  _measurePoints.append(MeasurePoint{ lat, lon });
  emit measurementChanged(measureSummary());
  update();
}

void ULogMapWidget::undoMeasurePoint()
{
  if (_measurePoints.isEmpty())
  {
    return;
  }
  // Undoing into a finished measurement picks it back up where it was, so
  // a double click that came one point too early is not a restart.
  _measureFinished = false;
  _measurePoints.removeLast();
  emit measurementChanged(measureSummary());
  update();
}

double ULogMapWidget::measuredDistance() const
{
  // The path as clicked, always open: two points measure the distance
  // between them, and the closing edge an area implies is not part of the
  // length anyone asked for.
  double total = 0.0;
  for (int i = 1; i < _measurePoints.size(); ++i)
  {
    total += groundDistanceMetres(_measurePoints[i - 1].lat, _measurePoints[i - 1].lon, _measurePoints[i].lat,
                                  _measurePoints[i].lon);
  }
  return total;
}

double ULogMapWidget::measuredArea() const
{
  if (_measurePoints.size() < 3)
  {
    return 0.0;
  }
  // Shoelace on a local tangent plane through the centroid: over an area
  // one flight can cover, the curvature the plane ignores is far below the
  // precision anyone reads off it.
  double latSum = 0.0;
  double lonSum = 0.0;
  for (const MeasurePoint& p : _measurePoints)
  {
    latSum += p.lat;
    lonSum += p.lon;
  }
  const double lat0 = latSum / _measurePoints.size();
  const double lon0 = lonSum / _measurePoints.size();
  double perLat = 0.0;
  double perLon = 0.0;
  metresPerDegree(lat0, &perLat, &perLon);

  double twiceArea = 0.0;
  for (int i = 0; i < _measurePoints.size(); ++i)
  {
    const MeasurePoint& a = _measurePoints[i];
    const MeasurePoint& b = _measurePoints[(i + 1) % _measurePoints.size()];
    const double ax = (a.lon - lon0) * perLon;
    const double ay = (a.lat - lat0) * perLat;
    const double bx = (b.lon - lon0) * perLon;
    const double by = (b.lat - lat0) * perLat;
    twiceArea += ax * by - bx * ay;
  }
  return std::abs(twiceArea) / 2.0;
}

QString ULogMapWidget::measureSummary() const
{
  if (_measurePoints.size() < 2)
  {
    return QString();
  }
  QString summary = "Path " + formatDistance(measuredDistance());
  if (_measurePoints.size() >= 3)
  {
    summary += "  |  Area " + formatArea(measuredArea());
  }
  return summary;
}

void ULogMapWidget::paintMeasure(QPainter& painter)
{
  if (_measurePoints.isEmpty())
  {
    return;
  }

  // Points that are not on screen-able ground (tilted view, past the
  // horizon) drop out, and the legs touching them with them.
  QVector<QPointF> screenPoints;
  QVector<bool> valid;
  screenPoints.reserve(_measurePoints.size());
  valid.reserve(_measurePoints.size());
  for (const MeasurePoint& p : _measurePoints)
  {
    QPointF s;
    const bool ok = mapToScreen(p.lat, p.lon, &s);
    screenPoints.append(s);
    valid.append(ok);
  }

  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  const QColor accent(0x00, 0xe5, 0xff);

  // The enclosed area, shaded, once there is one.
  if (_measurePoints.size() >= 3)
  {
    QPolygonF ring;
    bool allValid = true;
    for (int i = 0; i < screenPoints.size(); ++i)
    {
      allValid = allValid && valid[i];
      ring << screenPoints[i];
    }
    if (allValid)
    {
      painter.setPen(Qt::NoPen);
      painter.setBrush(QColor(0x00, 0xe5, 0xff, 45));
      painter.drawPolygon(ring);
    }
  }

  // Legs: a dark casing under a bright line, the same treatment the track
  // gets, so they stay readable over both imagery and street tiles.
  const int legs = _measurePoints.size() - 1;
  for (int i = 0; i < legs; ++i)
  {
    const int j = i + 1;
    if (!valid[i] || !valid[j])
    {
      continue;
    }
    painter.setPen(QPen(QColor(0, 0, 0, 160), 5.0, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(screenPoints[i], screenPoints[j]);
    painter.setPen(QPen(accent, 2.5, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(screenPoints[i], screenPoints[j]);
  }

  // The edge that closes the ring an area is measured over is drawn thin
  // and dashed: it says where the area comes from without pretending to be
  // part of the path that was clicked.
  if (_measurePoints.size() >= 3 && valid.first() && valid.last())
  {
    painter.setPen(QPen(QColor(0x00, 0xe5, 0xff, 150), 1.5, Qt::DashLine));
    painter.drawLine(screenPoints.last(), screenPoints.first());
  }

  // The leg being aimed, from the last point to the cursor.
  QPointF cursorPoint;
  bool showCursorLeg = false;
  double cursorLegMetres = 0.0;
  if (_measureMode && _measureCursorValid && !_measureFinished && valid.last())
  {
    double lat = 0.0;
    double lon = 0.0;
    if (screenToMap(_measureCursor, &lat, &lon))
    {
      cursorPoint = _measureCursor;
      showCursorLeg = true;
      cursorLegMetres = groundDistanceMetres(_measurePoints.last().lat, _measurePoints.last().lon, lat, lon);
      painter.setPen(QPen(QColor(0, 0, 0, 130), 4.0, Qt::DashLine));
      painter.drawLine(screenPoints.last(), cursorPoint);
      painter.setPen(QPen(accent, 1.5, Qt::DashLine));
      painter.drawLine(screenPoints.last(), cursorPoint);
    }
  }

  // Vertices.
  for (int i = 0; i < screenPoints.size(); ++i)
  {
    if (!valid[i])
    {
      continue;
    }
    painter.setPen(QPen(Qt::black, 1.5));
    painter.setBrush(i == 0 ? QColor(0x2e, 0xb8, 0x2e) : QColor(0xff, 0xff, 0xff));
    painter.drawEllipse(screenPoints[i], 4.5, 4.5);
  }

  // Per-leg lengths at the leg midpoints, plus the aimed leg's length.
  painter.setRenderHint(QPainter::Antialiasing, false);
  const QRect bounds = rect();
  const QFontMetrics fm(painter.font());
  for (int i = 0; i < legs; ++i)
  {
    const int j = i + 1;
    if (!valid[i] || !valid[j])
    {
      continue;
    }
    const double metres = groundDistanceMetres(_measurePoints[i].lat, _measurePoints[i].lon, _measurePoints[j].lat,
                                               _measurePoints[j].lon);
    const QPointF mid = (screenPoints[i] + screenPoints[j]) / 2.0;
    drawChip(painter, QPointF(mid.x(), mid.y() - fm.height()), formatDistance(metres), bounds, /*centred=*/true);
  }
  if (showCursorLeg)
  {
    drawChip(painter, QPointF(cursorPoint.x() + 14, cursorPoint.y() + 10), formatDistance(cursorLegMetres), bounds,
             /*centred=*/false);
  }

  // Totals, over the top-left corner where nothing else is drawn.
  const QString summary = measureSummary();
  if (!summary.isEmpty())
  {
    drawChip(painter, QPointF(bounds.left() + 8, bounds.top() + 8), summary, bounds, /*centred=*/false);
  }
  painter.restore();
}

// ---------------------------------------------------------------------
// Coordinate readout
// ---------------------------------------------------------------------

void ULogMapWidget::setPointInfoMode(bool on)
{
  if (_pointInfoMode == on)
  {
    return;
  }
  _pointInfoMode = on;
  if (on)
  {
    // One tool owns the left click at a time.
    if (_measureMode)
    {
      setMeasureMode(false);
      emit measureModeChanged(false);
    }
    if (_missionEditMode)
    {
      setMissionEditMode(false);
      emit missionEditModeChanged(false);
    }
    if (_areaEditMode)
    {
      setAreaEditMode(false);
      emit areaEditModeChanged(false);
    }
    setCursor(Qt::CrossCursor);
  }
  else
  {
    _hasPickedPoint = false;
    _pickedFix = -1;
    unsetCursor();
  }
  update();
}

void ULogMapWidget::clearPickedPoint()
{
  if (!_hasPickedPoint)
  {
    return;
  }
  _hasPickedPoint = false;
  _pickedFix = -1;
  update();
}

void ULogMapWidget::pickPointAt(const QPointF& screen)
{
  double lat = 0.0;
  double lon = 0.0;
  if (!screenToMap(screen, &lat, &lon))
  {
    return;  // clicked past the horizon - there is no ground there
  }

  // A click within reach of the flight path is taken as asking about that
  // fix, not about the patch of ground it happens to be over: it is the
  // logged position that is worth reading out, and it comes with the time
  // and altitude the bare ground point has no answer for.
  constexpr double kSnapPixels = 14.0;
  // The track is stored in WGS-84; the screen mapping works in the tiles'
  // datum, which differs on the AMap sources.
  const auto mapDatumOf = [this](const ULogGpsFix& fix, double* fixLat, double* fixLon) {
    if (sourceUsesGcj02())
    {
      wgs84ToGcj02(fix.lat, fix.lon, *fixLat, *fixLon);
    }
    else
    {
      *fixLat = fix.lat;
      *fixLon = fix.lon;
    }
  };

  _pickedFix = -1;
  double best = kSnapPixels * kSnapPixels;
  for (int i = 0; i < _track.size(); ++i)
  {
    double fixLat = 0.0;
    double fixLon = 0.0;
    mapDatumOf(_track[i], &fixLat, &fixLon);
    QPointF fixScreen;
    if (!mapToScreen(fixLat, fixLon, &fixScreen))
    {
      continue;
    }
    const QPointF delta = fixScreen - screen;
    const double distanceSq = delta.x() * delta.x() + delta.y() * delta.y();
    if (distanceSq < best)
    {
      best = distanceSq;
      _pickedFix = i;
    }
  }

  if (_pickedFix >= 0)
  {
    // Pin the fix itself rather than where the cursor landed near it.
    mapDatumOf(_track[_pickedFix], &_pickedLat, &_pickedLon);
  }
  else
  {
    _pickedLat = lat;
    _pickedLon = lon;
  }
  _hasPickedPoint = true;

  double wgsLat = _pickedLat;
  double wgsLon = _pickedLon;
  if (sourceUsesGcj02())
  {
    gcj02ToWgs84(_pickedLat, _pickedLon, wgsLat, wgsLon);
  }
  emit pointPicked(wgsLat, wgsLon);
  update();
}

QString ULogMapWidget::pickedPointSummary() const
{
  if (!_hasPickedPoint)
  {
    return QString();
  }

  // Reported in WGS-84 whatever the tiles use, because that is what the
  // log holds and what a mission planner expects; 7 decimals is the
  // resolution the autopilot itself logs to (1e-7 degrees, ~1 cm).
  double lat = _pickedLat;
  double lon = _pickedLon;
  if (sourceUsesGcj02())
  {
    gcj02ToWgs84(_pickedLat, _pickedLon, lat, lon);
  }
  QString summary = QString("%1, %2").arg(lat, 0, 'f', 7).arg(lon, 0, 'f', 7);

  if (_pickedFix >= 0 && _pickedFix < _track.size())
  {
    const ULogGpsFix& fix = _track[_pickedFix];
    summary += QString("  |  t %1 s  |  alt %2 m").arg(fix.timeSec, 0, 'f', 1).arg(fix.altMeters, 0, 'f', 1);
  }
  return summary;
}

void ULogMapWidget::paintPickedPoint(QPainter& painter)
{
  if (!_hasPickedPoint)
  {
    return;
  }
  QPointF screen;
  if (!mapToScreen(_pickedLat, _pickedLon, &screen))
  {
    return;  // the pin is behind the camera or over the horizon
  }

  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);

  // A ring with a cross through it: the exact spot stays visible at the
  // centre instead of being covered by the marker.
  const QColor accent = (_pickedFix >= 0) ? QColor(0xff, 0xd5, 0x4f) : QColor(0x4f, 0xc3, 0xf7);
  painter.setPen(QPen(QColor(0, 0, 0, 160), 4.0));
  painter.drawEllipse(screen, 7.0, 7.0);
  painter.setPen(QPen(accent, 2.0));
  painter.drawEllipse(screen, 7.0, 7.0);
  painter.setPen(QPen(accent, 1.5));
  painter.drawLine(screen + QPointF(-11, 0), screen + QPointF(-3, 0));
  painter.drawLine(screen + QPointF(3, 0), screen + QPointF(11, 0));
  painter.drawLine(screen + QPointF(0, -11), screen + QPointF(0, -3));
  painter.drawLine(screen + QPointF(0, 3), screen + QPointF(0, 11));

  painter.setRenderHint(QPainter::Antialiasing, false);
  QString text = pickedPointSummary();
  if (_showCopiedNotice)
  {
    text += "  (copied)";
  }
  drawChip(painter, QPointF(screen.x() + 14, screen.y() + 12), text, rect(), /*centred=*/false);
  painter.restore();
}

// ---------------------------------------------------------------------
// Mission overlay
// ---------------------------------------------------------------------

void ULogMapWidget::setMissionPoints(const QVector<ULogMapMissionPoint>& points)
{
  _missionPoints = points;
  update();
}

void ULogMapWidget::setMissionEditMode(bool on)
{
  if (_missionEditMode == on)
  {
    return;
  }
  _missionEditMode = on;
  if (on)
  {
    // Only one tool can own the left click.
    if (_measureMode)
    {
      setMeasureMode(false);
      emit measureModeChanged(false);
    }
    if (_pointInfoMode)
    {
      setPointInfoMode(false);
      emit pointInfoModeChanged(false);
    }
    setCursor(Qt::CrossCursor);
  }
  else
  {
    unsetCursor();
  }
  update();
}

void ULogMapWidget::setHighlightedMissionPoint(int index)
{
  if (_highlightedMissionPoint == index)
  {
    return;
  }
  _highlightedMissionPoint = index;
  update();
}

int ULogMapWidget::missionPointAt(const QPointF& screen) const
{
  // Nearest marker within its own radius, searched backwards so the last
  // drawn (topmost) wins where two overlap.
  constexpr double kHitRadius = 12.0;
  for (int i = _missionPoints.size() - 1; i >= 0; --i)
  {
    double lat = _missionPoints[i].lat;
    double lon = _missionPoints[i].lon;
    if (sourceUsesGcj02())
    {
      wgs84ToGcj02(_missionPoints[i].lat, _missionPoints[i].lon, lat, lon);
    }
    QPointF markerScreen;
    QPointF markerGround;
    if (!mapToScreenAtAltitude(lat, lon, _missionPoints[i].altMeters, &markerScreen, &markerGround))
    {
      continue;
    }
    const QPointF delta = markerScreen - screen;
    if (std::hypot(delta.x(), delta.y()) <= kHitRadius)
    {
      return i;
    }
  }
  return -1;
}

void ULogMapWidget::setAreaEditMode(bool on)
{
  if (_areaEditMode == on)
  {
    return;
  }
  _areaEditMode = on;
  if (on)
  {
    // One tool owns the left click at a time.
    if (_measureMode)
    {
      setMeasureMode(false);
      emit measureModeChanged(false);
    }
    if (_pointInfoMode)
    {
      setPointInfoMode(false);
      emit pointInfoModeChanged(false);
    }
    if (_missionEditMode)
    {
      setMissionEditMode(false);
      emit missionEditModeChanged(false);
    }
    setCursor(Qt::CrossCursor);
  }
  else
  {
    unsetCursor();
  }
  update();
}

void ULogMapWidget::clearArea()
{
  if (_areaPoints.isEmpty())
  {
    return;
  }
  _areaPoints.clear();
  emit areaChanged();
  update();
}

void ULogMapWidget::paintArea(QPainter& painter)
{
  if (_areaPoints.isEmpty())
  {
    return;
  }

  QPolygonF ring;
  QVector<QPointF> corners;
  for (const ULogMapMissionPoint& point : _areaPoints)
  {
    double lat = point.lat;
    double lon = point.lon;
    if (sourceUsesGcj02())
    {
      wgs84ToGcj02(point.lat, point.lon, lat, lon);
    }
    QPointF screen;
    if (!mapToScreen(lat, lon, &screen))
    {
      continue;
    }
    ring << screen;
    corners.append(screen);
  }
  if (corners.isEmpty())
  {
    return;
  }

  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  const QColor accent(0x26, 0xc6, 0xda);  // teal, distinct from track and plan
  if (ring.size() >= 3)
  {
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0x26, 0xc6, 0xda, 40));
    painter.drawPolygon(ring);
  }
  painter.setPen(QPen(accent, 2.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  painter.setBrush(Qt::NoBrush);
  if (ring.size() >= 2)
  {
    painter.drawPolygon(ring);
  }
  for (const QPointF& corner : corners)
  {
    painter.setPen(QPen(Qt::black, 1.5));
    painter.setBrush(accent);
    painter.drawEllipse(corner, 5.0, 5.0);
  }
  painter.restore();
}

void ULogMapWidget::paintMission(QPainter& painter)
{
  if (_missionPoints.isEmpty())
  {
    return;
  }

  // The waypoints are WGS-84; the screen mapping works in the tiles' own
  // datum, which differs on the AMap sources.
  QVector<QPointF> screenPoints;   // where the waypoint is, in the air
  QVector<QPointF> groundPoints;   // where its shadow falls
  QVector<bool> valid;
  screenPoints.reserve(_missionPoints.size());
  groundPoints.reserve(_missionPoints.size());
  valid.reserve(_missionPoints.size());
  for (const ULogMapMissionPoint& point : _missionPoints)
  {
    double lat = point.lat;
    double lon = point.lon;
    if (sourceUsesGcj02())
    {
      wgs84ToGcj02(point.lat, point.lon, lat, lon);
    }
    QPointF screen;
    QPointF ground;
    const bool ok = mapToScreenAtAltitude(lat, lon, point.altMeters, &screen, &ground);
    screenPoints.append(screen);
    groundPoints.append(ground);
    valid.append(ok);
  }

  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  const QColor accent(0x7c, 0x4d, 0xff);  // violet, so it is not the track's orange

  // Tilted, each waypoint stands on a drop line over its shadow, so its
  // height is readable and it is obvious which ground it is over.
  if (_viewMode == Tilted3D)
  {
    for (int i = 0; i < screenPoints.size(); ++i)
    {
      if (!valid[i])
      {
        continue;
      }
      painter.setPen(Qt::NoPen);
      painter.setBrush(QColor(0, 0, 0, 90));
      painter.drawEllipse(groundPoints[i], 5.0, 5.0 * std::cos(_tiltDeg * kPi / 180.0));
      painter.setPen(QPen(QColor(0x7c, 0x4d, 0xff, 140), 1.0, Qt::DashLine));
      painter.drawLine(groundPoints[i], screenPoints[i]);
    }
  }

  // The route between waypoints, dashed - it is a plan, not a path that
  // was flown.
  for (int i = 1; i < screenPoints.size(); ++i)
  {
    if (!valid[i - 1] || !valid[i])
    {
      continue;
    }
    painter.setPen(QPen(QColor(0, 0, 0, 150), 4.0, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(screenPoints[i - 1], screenPoints[i]);
    painter.setPen(QPen(accent, 2.0, Qt::DashLine, Qt::RoundCap));
    painter.drawLine(screenPoints[i - 1], screenPoints[i]);
  }

  // Numbered markers.
  const QFontMetrics fm(painter.font());
  for (int i = 0; i < screenPoints.size(); ++i)
  {
    if (!valid[i])
    {
      continue;
    }
    const double radius = (i == _highlightedMissionPoint) ? 13.0 : 10.0;
    painter.setPen(QPen(Qt::black, 1.5));
    painter.setBrush(accent);
    painter.drawEllipse(screenPoints[i], radius, radius);

    const QString label = _missionPoints[i].label;
    painter.setPen(Qt::white);
    painter.drawText(QRectF(screenPoints[i].x() - radius, screenPoints[i].y() - radius, radius * 2, radius * 2),
                     Qt::AlignCenter, label);
    Q_UNUSED(fm)
  }
  painter.restore();
}
