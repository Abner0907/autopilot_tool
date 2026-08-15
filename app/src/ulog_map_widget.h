#pragma once

#include <QWidget>
#include <QHash>
#include <QPixmap>
#include <QPointF>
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

  explicit ULogMapWidget(QWidget* parent = nullptr);

  void setTrack(const QVector<ULogGpsFix>& track);
  void clearTrack();
  bool hasTrack() const { return !_track.isEmpty(); }

  void setMapSource(MapSource source);
  MapSource mapSource() const { return _source; }
  static QString mapSourceName(MapSource source);

  // Frames the whole track (or does nothing if there isn't one).
  void zoomToTrack();

  // Replay marker: a top-down quadcopter silhouette drawn at `lat`/`lon`
  // and rotated to `yawDeg` (0 = north, clockwise). With following on,
  // the view re-centres on it as it moves.
  void setVehicle(double lat, double lon, double yawDeg, bool visible);
  void setVehicleIconSize(int pixels);
  void setFollowVehicle(bool follow);
  bool followVehicle() const { return _followVehicle; }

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

  QString tileUrl(int x, int y, int zoom) const;
  QString tileKey(int x, int y, int zoom) const;
  void requestTile(int x, int y, int zoom);
  void rebuildProjectedTrack();

  QNetworkAccessManager* _network;
  QHash<QString, QPixmap> _tiles;
  QSet<QString> _pending;

  QVector<ULogGpsFix> _track;
  QVector<QPointF> _projected;  // track in tile coords at _zoom
  bool _projectedValid = false;

  MapSource _source = GoogleHybrid;
  int _zoom = 16;
  QPointF _centerTile;  // view centre, in tile coordinates at _zoom
  bool _hasCenter = false;

  ULogGpsFix _vehicle;
  double _vehicleYawDeg = 0.0;
  bool _vehicleVisible = false;
  int _vehicleIconSize = 30;  // wingtip-to-wingtip, in pixels
  bool _followVehicle = false;

  bool _panning = false;
  QPoint _panStart;
  QPointF _panCenterStart;
};
