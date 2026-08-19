#pragma once

#include <QWidget>
#include <QHash>
#include <QPixmap>
#include <QPointF>
#include <QRectF>
#include <QVector>
#include <QSet>

class QNetworkAccessManager;
class QNetworkReply;

// One fix from vehicle_gps_position, already scaled to real units.
struct ULogGpsFix
{
  double lat = 0.0;      // degrees, WGS-84
  double lon = 0.0;      // degrees, WGS-84
  double altMeters = 0.0;
  double timeSec = 0.0;  // seconds since the log started
};

// Slippy-map view of a flight's GPS track, drawn over XYZ raster tiles
// fetched on demand (Google or AMap/Gaode, selectable) - the same tile
// sources mavftp_gui.py offers in its map view.
//
// Tiles are plain HTTP requests through QNetworkAccessManager, so this
// needs no QtWebEngine and no map SDK; the widget is painted with
// QPainter like the rest of the app's plots.
class ULogMapWidget : public QWidget
{
  Q_OBJECT
public:
  enum MapSource
  {
    GoogleHybrid,
    GoogleNormal,
    GoogleSatellite,
    AMapHybrid,
    AMapNormal,
    AMapSatellite,
  };

  // Flat2D is the plain top-down slippy map. Tilted3D projects the same
  // tiles onto a ground plane seen from a tilted camera and lifts the
  // track to its logged altitude, so the flight's vertical profile is
  // visible in the map itself.
  enum ViewMode
  {
    Flat2D,
    Tilted3D,
  };

  explicit ULogMapWidget(QWidget* parent = nullptr);

  void setTrack(const QVector<ULogGpsFix>& track);
  void clearTrack();
  bool hasTrack() const { return !_track.isEmpty(); }

  void setMapSource(MapSource source);
  MapSource mapSource() const { return _source; }
  static QString mapSourceName(MapSource source);

  // Frames the whole track (or does nothing if there isn't one).
  void zoomToTrack();
  // Re-centres on the replay marker without changing the zoom - the way
  // back when zooming or panning has left it off screen.
  void centreOnVehicle();

  // Replay marker: a quadcopter silhouette drawn at `lat`/`lon`, rotated
  // to `yawDeg` (0 = north, clockwise). In Tilted3D it floats at
  // `altMeters` above the ground with a drop line to its shadow. With
  // following on, the view re-centres on it as it moves.
  void setVehicle(double lat, double lon, double altMeters, double yawDeg, bool visible);
  void setVehicleIconSize(int pixels);
  void setFollowVehicle(bool follow);
  bool followVehicle() const { return _followVehicle; }

  void setViewMode(ViewMode mode);
  ViewMode viewMode() const { return _viewMode; }
  // Camera tilt away from straight down, in degrees (0 = top-down).
  void setTilt(double degrees);
  double tilt() const { return _tiltDeg; }
  // Compass direction drawn towards the top of the view.
  void setBearing(double degrees);
  double bearing() const { return _bearingDeg; }
  // Altitudes are drawn true to scale times this factor; a small flight
  // area needs some exaggeration before its profile is readable.
  void setAltitudeScale(double factor);
  double altitudeScale() const { return _altScale; }

  // Google serves WGS-84 tiles, AMap serves GCJ-02 ("Mars coordinates")
  // ones. PX4 logs WGS-84, so a track drawn straight onto AMap tiles sits
  // a few hundred metres off inside China unless it is shifted first.
  // Outside China GCJ-02 is defined to equal WGS-84 and this is a no-op.
  static void wgs84ToGcj02(double lat, double lon, double& outLat, double& outLon);

protected:
  void paintEvent(QPaintEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;

private slots:
  void onTileFetched(QNetworkReply* reply);

private:
  // Web-Mercator helpers: "tile coordinates" are continuous, so integer
  // parts index a tile and fractional parts locate a point inside it.
  static double lonToTileX(double lon, int zoom);
  static double latToTileY(double lat, int zoom);
  static double tileXToLon(double x, int zoom);
  static double tileYToLat(double y, int zoom);

  bool sourceUsesGcj02() const;
  QPointF projected(const ULogGpsFix& fix, int zoom) const;

  // Perspective camera used by Tilted3D. World coordinates are "pixels at
  // the current zoom" relative to the view centre: X east, Y north, Z up.
  // Kept as a plain struct rebuilt per paint so nothing has to be
  // invalidated when the zoom, tilt or bearing changes.
  struct Camera3D
  {
    double focal = 1.0;
    double distance = 1.0;  // camera to view centre
    double sinTilt = 0.0;
    double cosTilt = 1.0;
    double sinBearing = 0.0;
    double cosBearing = 1.0;
    QPointF screenCentre;

    QPointF project(double x, double y, double z, double* depth) const;
    // Ground point (z = 0) under a screen position, in world units.
    // False when that ray passes above the horizon.
    bool groundAt(const QPointF& screen, QPointF* world) const;
  };

  Camera3D camera3D() const;
  // Metres to world units, from the web-Mercator scale at this latitude.
  double metresToPixels(double lat) const;

  // Puts the marker at the middle of the view - on its ground position
  // in the flat view, on where it is actually drawn when tilted.
  void recentreOnVehicle();

  void paintFlat(QPainter& painter);
  void paintTilted(QPainter& painter);
  void paintVehicleIcon(QPainter& painter, const QPointF& pos, double screenYawDeg);
  // Edge arrow pointing at the replay marker when it is off screen (or
  // behind the 3D camera), with how far away it is.
  void paintOffscreenHint(QPainter& painter);
  // North indicator, drawn while the view is tilted (the flat view is
  // always north-up). Clicking it turns the map back to north.
  void paintCompass(QPainter& painter);
  QRectF compassRect() const;

  QString tileUrl(int x, int y, int zoom) const;
  QString tileKey(int x, int y, int zoom) const;
  void requestTile(int x, int y, int zoom);
  // Highest zoom the current provider actually serves imagery for. Above
  // it there is nothing to fetch, so the view upscales what it has.
  int maxTileZoom() const;
  // The tile itself if it is cached, otherwise the matching part of an
  // already-cached tile from a lower zoom - which is what keeps the map
  // on screen while a new zoom level loads.
  bool cachedTile(int x, int y, int zoom, QPixmap* pixmap, QRectF* source) const;
  void rebuildProjectedTrack();

  QNetworkAccessManager* _network;
  QHash<QString, QPixmap> _tiles;
  QVector<QString> _tileOrder;  // insertion order, for eviction
  QSet<QString> _pending;
  // Tiles the server said do not exist. Without this every repaint asks
  // again, which is how a few missing tiles turn into a rate-limited
  // provider and an empty map.
  QSet<QString> _missing;

  QVector<ULogGpsFix> _track;
  QVector<QPointF> _projected;  // track in tile coords at _zoom
  bool _projectedValid = false;
  // Ground datum for the 3D view: the lowest fix in the track, so the
  // profile starts at zero rather than at the GPS ellipsoid.
  double _altMin = 0.0;
  double _altMax = 0.0;

  MapSource _source = GoogleHybrid;
  int _zoom = 16;
  QPointF _centerTile;  // view centre, in tile coordinates at _zoom
  bool _hasCenter = false;

  ViewMode _viewMode = Flat2D;
  double _tiltDeg = 55.0;
  double _bearingDeg = 0.0;
  double _altScale = 2.0;

  ULogGpsFix _vehicle;
  double _vehicleYawDeg = 0.0;
  bool _vehicleVisible = false;
  int _vehicleIconSize = 30;  // wingtip-to-wingtip, in pixels
  bool _followVehicle = false;

  bool _panning = false;
  QPoint _panStart;
  QPointF _panCenterStart;

  // Right-drag orbits the 3D camera (tilt and bearing).
  bool _orbiting = false;
  QPoint _orbitStart;
  double _orbitTiltStart = 0.0;
  double _orbitBearingStart = 0.0;
};
