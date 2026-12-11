#pragma once

#include <QWidget>
#include <QHash>
#include <QPixmap>
#include <QPointF>
#include <QRectF>
#include <QString>
#include <QVector>
#include <QSet>

class QNetworkAccessManager;
class QNetworkReply;
class QTimer;

// One fix from vehicle_gps_position, already scaled to real units.
struct ULogGpsFix
{
  double lat = 0.0;      // degrees, WGS-84
  double lon = 0.0;      // degrees, WGS-84
  double altMeters = 0.0;
  double timeSec = 0.0;  // seconds since the log started
};

// One mission waypoint as the map draws it: a position in WGS-84 and the
// label to put in its marker (its number, normally).
struct ULogMapMissionPoint
{
  double lat = 0.0;
  double lon = 0.0;
  // Height above home, in metres. The tilted view lifts the marker to it,
  // as it does the vehicle - a plan drawn flat on the ground says nothing
  // about whether it clears anything.
  double altMeters = 0.0;
  QString label;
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

  // `refit` frames the whole track, which is what opening a log wants.
  // A live track that grows as the vehicle flies must pass false: refitting
  // on every new fix re-zooms the map out from under whoever is looking at
  // it, and undoes every zoom and pan as soon as the vehicle moves.
  void setTrack(const QVector<ULogGpsFix>& track, bool refit = true);
  void clearTrack(bool resetView = false);
  bool hasTrack() const { return !_track.isEmpty(); }

  void setMapSource(MapSource source);
  MapSource mapSource() const { return _source; }
  static QString mapSourceName(MapSource source);
  void setScaleBarVisible(bool visible);
  void setEmptyMessage(const QString& text);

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

  // Measure tool. With it on, clicking the map lays out a path: every leg
  // is labelled with its length and the running total is drawn beside the
  // last point; from the third point on, the polygon those points enclose
  // is shaded and labelled with its area. Dragging still pans - only a
  // click that does not move adds a point.
  //
  //   double click            - finish; the result stays on the map and
  //                             the next click starts a new measurement
  //   right click / Backspace - undo the last point
  //   Esc                     - clear it and leave the tool
  void setMeasureMode(bool on);
  bool measureMode() const { return _measureMode; }
  void clearMeasurement();
  bool hasMeasurement() const { return !_measurePoints.isEmpty(); }
  // Path length in metres, and the enclosed area in square metres (zero
  // with fewer than three points).
  double measuredDistance() const;
  double measuredArea() const;

  // Coordinate readout. With it on, clicking the map pins that spot and
  // draws its WGS-84 latitude and longitude - the same datum the log
  // records, so a coordinate read off the map can be typed straight into a
  // mission or compared with a fix. Clicking within reach of the flight
  // path reads out that logged fix instead of the bare ground position,
  // with its altitude and time.
  //
  //   double click - copy the coordinates to the clipboard
  //   right click  - clear the pin
  //   Esc          - clear it and leave the tool
  void setPointInfoMode(bool on);
  bool pointInfoMode() const { return _pointInfoMode; }
  void clearPickedPoint();

  // Mission overlay: the waypoints are drawn in order, joined by a dashed
  // line, each in a numbered marker. Positions are WGS-84, like the track.
  void setMissionPoints(const QVector<ULogMapMissionPoint>& points);
  // With this on, clicking the map asks for a waypoint there rather than
  // measuring or reading out a coordinate (missionPointRequested).
  void setMissionEditMode(bool on);
  bool missionEditMode() const { return _missionEditMode; }
  // Marks one waypoint as the one being edited.
  void setHighlightedMissionPoint(int index);

  // Area tool: clicking lays out the corners of a polygon - the ground a
  // survey covers, or a structure's footprint. It is drawn shaded and
  // handed to whoever asked for it; the map does not know what it is for.
  void setAreaEditMode(bool on);
  bool areaEditMode() const { return _areaEditMode; }
  void clearArea();
  // Corners in WGS-84, in the order they were clicked.
  QVector<ULogMapMissionPoint> areaPoints() const { return _areaPoints; }

  // Google serves WGS-84 tiles, AMap serves GCJ-02 ("Mars coordinates")
  // ones. PX4 logs WGS-84, so a track drawn straight onto AMap tiles sits
  // a few hundred metres off inside China unless it is shifted first.
  // Outside China GCJ-02 is defined to equal WGS-84 and this is a no-op.
  static void wgs84ToGcj02(double lat, double lon, double& outLat, double& outLon);
  // The way back, for turning a position picked off AMap tiles into the
  // datum the log (and every other tool) speaks.
  static void gcj02ToWgs84(double lat, double lon, double& outLat, double& outLon);




signals:
  void tiltChanged(double degrees);

  // Emitted when the tool turns itself off (Esc), so a toolbar button
  // following it can come back up.
  void measureModeChanged(bool on);
  // The measurement changed: a point added, undone, or cleared. Carries
  // the same summary the map draws, or an empty string when there is
  // nothing measured.
  void measurementChanged(const QString& summary);

  // Same idea for the coordinate readout.
  void pointInfoModeChanged(bool on);
  void missionEditModeChanged(bool on);
  // A click while the mission tool is on, in WGS-84. The window decides
  // what to make of it - this widget draws waypoints, it does not own them.
  void missionPointRequested(double lat, double lon);
  // A marker was dragged to a new place, in WGS-84.
  void missionPointMoved(int index, double lat, double lon);
  void areaEditModeChanged(bool on);
  // A corner was added or removed; the area is areaPoints().
  void areaChanged();

  // A point was picked, in WGS-84. Hosts use it to show the coordinates
  // outside the map as well - the panel's summary line, a status bar.
  void pointPicked(double lat, double lon);

protected:
  void paintEvent(QPaintEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void leaveEvent(QEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;

private slots:
  void onTileFetched(QNetworkReply* reply);
  // Repaints are coalesced: a busy view finishes dozens of tiles in a
  // burst, and repainting once per arrival is what makes it stutter.
  void onRepaintTimeout();
  // A tile that failed for a transient reason becomes fetchable again.
  void onRetryTimeout();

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

  // The scene is drawn in two cached layers plus a live one, because a
  // repaint is usually triggered by something that changed in only one of
  // them: a tile arriving does not move the track, and the replay marker
  // moves without touching either. Rebuilding all of it every time is
  // what makes a loading log stutter.
  //
  //   ground - map tiles (and the 3D sky); invalidated by the view
  //            changing or by a tile landing
  //   track  - the flight path and its end markers; invalidated by the
  //            view or the track changing, but not by tiles
  //   live   - replay marker, off-screen hint, compass, status strip
  void ensureGroundCache();
  void ensureTrackCache();
  void invalidateGroundCache() { _groundCacheValid = false; }
  void invalidateTrackCache() { _trackCacheValid = false; }
  void invalidateCaches();

  void paintGroundFlat(QPainter& painter);
  void paintGround3D(QPainter& painter);
  void paintTrackFlat(QPainter& painter);
  // The flight path in the tilted view, batched by altitude colour.
  void paintTrack3D(QPainter& painter, const Camera3D& camera);
  void paintVehicle(QPainter& painter);
  // Ground plane of the tilted view, drawn coarse-to-fine: distant ground
  // is covered by a few low-zoom tiles and only what is near the camera
  // gets full detail.
  void paintGroundTiles(QPainter& painter, const Camera3D& camera, double minX, double maxX, double minY,
                        double maxY);
  void paintVehicleIcon(QPainter& painter, const QPointF& pos, double screenYawDeg);
  // Edge arrow pointing at the replay marker when it is off screen (or
  // behind the 3D camera), with how far away it is.
  void paintOffscreenHint(QPainter& painter);
  // North indicator, drawn while the view is tilted (the flat view is
  // always north-up). Clicking it turns the map back to north.
  void paintCompass(QPainter& painter);
  QRectF compassRect() const;

  // Screen position to the map's own datum and back (that datum is GCJ-02
  // on the AMap sources, WGS-84 everywhere else - see wgs84ToGcj02). Both
  // fail for a point that is not on the visible ground, which in the
  // tilted view means beyond the horizon or behind the camera.
  bool screenToMap(const QPointF& screen, double* lat, double* lon) const;
  bool mapToScreen(double lat, double lon, QPointF* screen) const;
  // The same, for a point at an altitude: `screen` is where it appears in
  // the air and `ground` where its shadow falls. In the flat view the two
  // are the same point.
  bool mapToScreenAtAltitude(double lat, double lon, double altMeters, QPointF* screen, QPointF* ground) const;

  // The measured path, its legs and (from three points) the polygon they
  // enclose, drawn straight onto the widget - it changes with the cursor,
  // so it does not belong in either cached layer.
  void paintMeasure(QPainter& painter);

  void paintMission(QPainter& painter);
  void paintArea(QPainter& painter);
  // Index of the mission marker under a screen position, or -1.
  int missionPointAt(const QPointF& screen) const;

  // The picked point's pin and its coordinate box.
  void paintPickedPoint(QPainter& painter);
  void pickPointAt(const QPointF& screen);
  // Text of the coordinate box: the position itself, plus the logged fix
  // when the click was near one.
  QString pickedPointSummary() const;
  // Adds a point at a screen position; ignored when that position is not
  // on the ground.
  void addMeasurePoint(const QPointF& screen);
  void undoMeasurePoint();
  QString measureSummary() const;

  QString tileUrl(int x, int y, int zoom) const;
  QString tileKey(int x, int y, int zoom) const;
  // Notes that a tile is wanted this frame. Nothing is fetched here: the
  // queue is drained after the paint, a few tiles at a time and nearest
  // first, so a wide view cannot fire hundreds of parallel requests at
  // the provider (which answers a flood with rate limiting, not tiles).
  void requestTile(int x, int y, int zoom, double priority);
  void beginTileFrame();
  void pumpTileQueue();
  void sendTileRequest(const QString& key, const QString& url);
  // True while a tile is known-missing, or is backing off after a failure.
  bool tileBlocked(const QString& key) const;
  void noteTileFailure(const QString& key, QNetworkReply* reply);
  void insertTile(const QString& key, const QPixmap& pixmap, int zoom);
  void evictTiles();
  void scheduleRepaint();
  // Highest zoom the current provider actually serves imagery for. Above
  // it there is nothing to fetch, so the view upscales what it has.
  int maxTileZoom() const;
  // The tile itself if it is cached, otherwise the matching part of an
  // already-cached tile from a lower zoom - which is what keeps the map
  // on screen while a new zoom level loads.
  bool cachedTile(int x, int y, int zoom, QPixmap* pixmap, QRectF* source) const;
  void rebuildProjectedTrack();

  struct CachedTile
  {
    QPixmap pixmap;
    quint64 used = 0;   // LRU stamp; low-zoom tiles carry a large bonus
    quint64 frame = 0;  // last ground frame that drew with this tile
  };

  // Why a tile is not being fetched, and when (if ever) to try again.
  struct TileFailure
  {
    int attempts = 0;
    qint64 retryAtMs = 0;
    bool permanent = false;
  };

  struct WantedTile
  {
    QString key;
    QString url;
    double priority = 0.0;  // pixels from the view centre; smaller first
  };

  // Everything a cached layer's contents depend on. Two identical keys
  // mean the layer would come out pixel for pixel the same, so it can
  // simply be blitted again.
  struct ViewKey
  {
    int zoom = -1;
    double centreX = 0.0;
    double centreY = 0.0;
    int width = 0;
    int height = 0;
    int mode = 0;
    int source = -1;
    double tilt = 0.0;
    double bearing = 0.0;
    double altScale = 0.0;
    quint64 track = 0;  // bumped whenever the track itself is replaced

    bool operator==(const ViewKey& other) const
    {
      return zoom == other.zoom && centreX == other.centreX && centreY == other.centreY && width == other.width &&
             height == other.height && mode == other.mode && source == other.source && tilt == other.tilt &&
             bearing == other.bearing && altScale == other.altScale && track == other.track;
    }
    bool operator!=(const ViewKey& other) const { return !(*this == other); }
  };

  ViewKey currentViewKey() const;

  // Refreshes a cache hit's LRU stamp and marks it as in use by the frame
  // being drawn, which is what keeps eviction off the tiles on screen.
  void touchTile(CachedTile& tile, int zoom) const;

  QNetworkAccessManager* _network;
  // Mutable so a cache hit can refresh the LRU stamp from const paint
  // helpers - eviction that ignores use is what threw away the tiles
  // still on screen.
  mutable QHash<QString, CachedTile> _tiles;
  mutable quint64 _tileClock = 0;
  // Bumped once per ground-layer rebuild. Tiles carrying the current
  // value are the ones that frame is drawing with, and are never evicted.
  quint64 _tileFrame = 1;
  QSet<QString> _pending;
  // Tiles that failed. A 404 is permanent; a 403 (which is how the
  // providers say "slow down") or a dropped connection is retried with a
  // growing delay, because blacklisting those is what emptied the map
  // after a few minutes of panning.
  QHash<QString, TileFailure> _failed;
  QVector<WantedTile> _wanted;  // sorted worst-first; the best is popped
  QSet<QString> _wantedKeys;
  QTimer* _repaintTimer;
  QTimer* _retryTimer;
  // Bumped by every tile that lands, so the ground layer knows it has
  // gone out of date without having to compare anything.
  quint64 _tileGeneration = 0;
  quint64 _trackGeneration = 0;

  QPixmap _groundCache;
  ViewKey _groundKey;
  quint64 _groundTileGeneration = 0;
  bool _groundCacheValid = false;

  QPixmap _trackCache;
  ViewKey _trackKey;
  bool _trackCacheValid = false;

  QVector<ULogGpsFix> _track;
  QVector<QPointF> _projected;   // track in tile coords at _zoom, thinned
  QVector<float> _projectedAlt;  // altitude of each kept point, metres
  bool _projectedValid = false;
  // Ground datum for the 3D view: the lowest fix in the track, so the
  // profile starts at zero rather than at the GPS ellipsoid.
  double _altMin = 0.0;
  double _altMax = 0.0;

  MapSource _source = GoogleHybrid;
  int _zoom = 16;
  QPointF _centerTile;  // view centre, in tile coordinates at _zoom
  bool _hasCenter = false;
  bool _showScaleBar = false;
  QString _emptyMessage = QStringLiteral("No valid positions in this log.");

  ViewMode _viewMode = Flat2D;
  double _tiltDeg = 55.0;
  double _bearingDeg = 0.0;
  double _altScale = 2.0;

  ULogGpsFix _vehicle;
  double _vehicleYawDeg = 0.0;
  bool _vehicleVisible = false;
  int _vehicleIconSize = 30;  // wingtip-to-wingtip, in pixels
  bool _followVehicle = false;

  // One clicked point, in the map's datum, so it stays on the ground it
  // was put on through any zoom, pan, tilt or bearing.
  struct MeasurePoint
  {
    double lat = 0.0;
    double lon = 0.0;
  };

  bool _missionEditMode = false;
  QVector<ULogMapMissionPoint> _missionPoints;
  // Marker being dragged, or -1. Dragging one moves that waypoint rather
  // than the map, which is how a plan is adjusted in QGC.
  int _draggedMissionPoint = -1;
  bool _areaEditMode = false;
  QVector<ULogMapMissionPoint> _areaPoints;
  // Which one is selected in the plan, drawn larger so the table and the
  // map agree on what is being worked on.
  int _highlightedMissionPoint = -1;

  bool _pointInfoMode = false;
  bool _hasPickedPoint = false;
  // In the map's datum, like a measure point, so the pin stays on the
  // ground it was put on; the readout converts to WGS-84.
  double _pickedLat = 0.0;
  double _pickedLon = 0.0;
  // Index into _track of the fix the click landed on, or -1 when it was
  // not close enough to one to be reading a logged position.
  int _pickedFix = -1;
  // Shown for a moment after a double click has put the coordinates on
  // the clipboard.
  bool _showCopiedNotice = false;

  bool _measureMode = false;
  QVector<MeasurePoint> _measurePoints;
  // Set by the double click that ends a measurement: the result stays on
  // the map, but no more points are added to it and the leg that was
  // following the cursor stops. The next click starts a fresh one.
  bool _measureFinished = false;
  // Where the next point would land, for the leg drawn from the last
  // point to the cursor.
  QPointF _measureCursor;
  bool _measureCursorValid = false;

  bool _panning = false;
  QPoint _panStart;
  QPointF _panCenterStart;

  // Right-drag orbits the 3D camera (tilt and bearing).
  bool _orbiting = false;
  QPoint _orbitStart;
  double _orbitTiltStart = 0.0;
  double _orbitBearingStart = 0.0;
};
