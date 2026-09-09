#pragma once

#include <QWidget>
#include <QPoint>
#include <QString>
#include <QVector>

// One sample of a three-signal series, plus the time it was logged at
// (which is what the colour ramp reads).
struct ULog3DPoint
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double t = 0.0;
};

// Scatter/line view of three timeseries plotted against each other in 3D,
// for the shapes that only show up in three dimensions: a magnetometer's
// calibration sphere, a gyro triple's rate envelope, a position track.
//
// Drawn with QPainter and a hand-rolled camera rather than a 3D toolkit,
// like the tilted map view - it needs no OpenGL, no QtDataVisualization,
// and behaves the same everywhere the rest of the app already runs.
//
//   left-drag    orbit (yaw / pitch)
//   right-drag   move the view
//   wheel        zoom
//   double-click back to the default view
class ULog3DPlotWidget : public QWidget
{
  Q_OBJECT
public:
  enum Style
  {
    Points,
    Line,
    PointsAndLine,
  };

  // The views an engineering drawing uses.
  //
  // The first six are the axis-aligned sight views: each looks straight
  // down one axis, so the plot reads as a flat 2D projection of the other
  // two and a measurement taken off it is true.
  //
  //   Front   from -Y   X right, Z up
  //   Rear    from +Y   X left,  Z up
  //   Left    from -X   Y left,  Z up
  //   Right   from +X   Y right, Z up
  //   Top     from +Z   X right, Y up   (the bird's-eye view)
  //   Bottom  from -Z   X right, Y down
  //
  // The last three show all three axes at once, and differ in how they
  // trade accuracy for readability:
  //
  //   Isometric    the three axes equally foreshortened and 120 degrees
  //                apart, drawn without perspective - so a length along
  //                any axis is to the same scale, which is what makes it
  //                the one 3D view you can measure on.
  //   Perspective  a real camera: nearer is bigger, parallel lines
  //                converge. Nothing measures true, but a shape reads as
  //                solid, which is what the eye wants.
  //   Oblique      the front face drawn true - square on, undistorted,
  //                exactly as the front view has it - with the depth axis
  //                sheared off at 45 degrees behind it. A cabinet
  //                oblique: depth at half scale, since drawing it full
  //                length makes the shape look far deeper than it is.
  // How the camera turns three coordinates into two. Orbiting by hand
  // always lands back on Perspective: the other two are constructions
  // that only mean anything at the angles they are defined at.
  enum class Projection
  {
    Perspective,   // a real camera, with convergence
    Orthographic,  // parallel rays - the sight views and the isometric
    Oblique,       // front face true, depth sheared off behind it
  };

  enum StandardView
  {
    FrontView,
    RearView,
    LeftView,
    RightView,
    TopView,
    BottomView,
    IsometricView,
    PerspectiveView,
    ObliqueView,
  };

  explicit ULog3DPlotWidget(QWidget* parent = nullptr);

  // `labels` name the three axes; they are drawn at the ends of the axis
  // arrows and in the legend.
  void setSeries(const QVector<ULog3DPoint>& points, const QString& xLabel, const QString& yLabel,
                 const QString& zLabel);
  void clear();
  // Live feed: appends one sample and, once there are more than
  // `maxPoints` of them, drops the oldest. Bounds and decimation are
  // updated as it goes, so a telemetry stream arriving several times a
  // second costs nothing like rebuilding the series each time.
  // maxPoints <= 0 keeps everything.
  void appendPoint(const ULog3DPoint& point, int maxPoints = 0);
  // Shown in place of the data when there is none - a 3D window whose
  // signals are missing from the log just opened says so, rather than
  // sitting blank.
  void setPlaceholder(const QString& text);

  void setStyle(Style style);
  Style style() const { return _style; }

  // One scale for all three axes, so a sphere looks like a sphere. Off,
  // each axis is stretched to its own range, which is what you want when
  // the three signals have nothing to do with each other.
  void setEqualAxes(bool equal);
  bool equalAxes() const { return _equalAxes; }

  // Colour along the time axis (blue at the start of the log, red at the
  // end) instead of one flat colour.
  void setColorByTime(bool byTime);
  bool colorByTime() const { return _colorByTime; }

  // Snaps the camera to one of the named views. The six axis-aligned ones
  // are drawn without perspective, so a top view is a true plan and the
  // bounding box comes out as a rectangle rather than a frustum; orbiting
  // by hand afterwards goes back to the perspective camera.
  void setStandardView(StandardView view);
  // Which named view the camera is currently in, or -1 once it has been
  // orbited away from all of them.
  int currentStandardView() const;
  static QString standardViewName(StandardView view);

  void resetView();

signals:
  // Any change of yaw or pitch, from a preset or from the mouse. Lets a
  // view picker follow the camera instead of going stale.
  void orientationChanged();

protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  // 1-6 pick the six sight views, 7/8/9 the isometric, perspective and
  // oblique ones, and 0 goes back to the default (perspective).
  void keyPressEvent(QKeyEvent* event) override;

private:
  // Data space -> a cube centred on the origin, then orbited and
  // projected. Keeping the normalisation separate from the camera is what
  // lets "equal axes" be a toggle rather than a rebuild.
  struct Camera
  {
    double sinYaw = 0.0;
    double cosYaw = 1.0;
    double sinPitch = 0.0;
    double cosPitch = 1.0;
    double distance = 3.0;
    double focal = 1.0;
    QPointF screenCentre;
    QPointF pan;
    // Oblique only: the receding axis is not rotated into the picture but
    // sheared across it, so these are its on-screen direction (scaled by
    // the depth ratio) rather than anything the yaw/pitch above describe.
    bool oblique = false;
    double obliqueDx = 0.0;
    double obliqueDy = 0.0;
    double obliqueScale = 1.0;

    // Returns false when the point falls behind the camera.
    bool project(double x, double y, double z, QPointF* out, double* depth) const;
  };

  Camera camera() const;
  // Normalised (unit-cube) coordinates of a data point.
  void normalise(const ULog3DPoint& p, double* x, double* y, double* z) const;
  void recomputeBounds();
  // How much of the data is drawn, from how much there is. O(1), so the
  // live feed can call it per sample.
  void updateStride();

  void paintBox(QPainter& painter, const Camera& camera);
  // The two corner readouts, drawn last so nothing crosses them.
  void paintBoxLabels(QPainter& painter, const Camera& camera);
  void paintAxes(QPainter& painter, const Camera& camera);
  void paintData(QPainter& painter, const Camera& camera);
  void paintLegend(QPainter& painter);

  static QString formatValue(double v);

  QVector<ULog3DPoint> _points;
  QString _xLabel;
  QString _yLabel;
  QString _zLabel;
  QString _placeholder = "No data.";

  double _min[3] = { 0.0, 0.0, 0.0 };
  double _max[3] = { 1.0, 1.0, 1.0 };
  double _tMin = 0.0;
  double _tMax = 1.0;
  // Drawing every sample of a long log costs far more than it shows, so
  // the data is strided down to a bounded number of points.
  int _stride = 1;
  int _drawnPoints = 0;

  double _yawDeg = 35.0;
  double _pitchDeg = 22.0;
  double _zoom = 1.0;
  QPointF _pan;

  Style _style = PointsAndLine;
  bool _equalAxes = true;
  bool _colorByTime = true;
  Projection _projection = Projection::Perspective;

  bool _orbiting = false;
  bool _panning = false;
  QPoint _dragStart;
  double _dragYaw = 0.0;
  double _dragPitch = 0.0;
  QPointF _dragPan;
};
