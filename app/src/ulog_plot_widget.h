#pragma once

#include <QWidget>
#include <QColor>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QImage>
#include <QPointF>
#include <QRectF>
#include <QVector>
#include <memory>
#include <vector>

#include "ulog_curve_data.h"
#include "ulog_transform_spec.h"

// Mime type carrying a newline-separated list of curve names when dragging
// from the curve tree onto a plot - the same idea as PlotJuggler's
// "curveslist/add_curve".
const char* ulogCurveMimeType();

// Mime type for a right-button drag of exactly two curves, which creates
// an XY plot (first = X axis, second = Y axis) - PlotJuggler's
// "curveslist/new_XY_axis".
const char* ulogXYMimeType();

// ULogCurveData - the sampled curve itself, plus the min/max pyramid that
// keeps drawing and auto-scaling bounded by the plot's width instead of by
// the sample count - now lives in ulog_curve_data.h, included above.

// A single plot pane, modeled on PlotJuggler's PlotWidget:
//  - several curves sharing one X (time) axis
//  - wheel = zoom about the cursor, left-drag = zoom to rectangle,
//    ctrl+left-drag = pan, double-click = zoom to fit
//  - a vertical time tracker showing each curve's value at the cursor
//  - curves are added by dropping them from the curve tree
//
// Rendering uses the same trick that keeps PlotJuggler responsive on large
// logs: Qwt's FilterPointsAggressive/ClipPolygons, reimplemented here as
// min/max decimation (see decimate()). Without it, drawing a polyline with
// one point per sample - hundreds of thousands of them for a real flight
// log - is what made the previous plot unusably slow.
class ULogPlotWidget : public QWidget
{
  Q_OBJECT
public:
  // Same set PlotJuggler offers (PlotWidgetBase::CurveStyle).
  enum CurveStyle
  {
    Lines,
    Dots,
    LinesAndDots,
    Sticks,
    Steps,
  };

  explicit ULogPlotWidget(QWidget* parent = nullptr);

  // An XY plot draws one curve's values against another's instead of
  // against time, so it is excluded from the shared time axis and from the
  // time tracker.
  bool isXYPlot() const { return _isXY; }
  // `sourceNames` are the two curves the pair was built from, in
  // [x, y] order. They are what the layout has to record: the drawn
  // curve's name is a combined "y vs x" label that resolves to nothing.
  //
  // Several XY curves can share one plot - a second trajectory dropped on
  // it is added next to the first, the way time curves are - so the first
  // one dropped on a time plot converts it, and the rest join in. Mixing
  // time curves back in is what stays disallowed: the X axis is a signal's
  // value there, not time.
  void addXYCurve(const QString& label, const QStringList& sourceNames,
                  const std::shared_ptr<const ULogCurveData>& xyData);
  // One [x, y] pair per XY curve, in the order they were added - what the
  // layout records in place of the drawn curves' combined labels.
  QVector<QStringList> xySourcePairs() const;

  void setCurveStyle(CurveStyle style);
  CurveStyle curveStyle() const { return _style; }

  // Replaces a curve's displayed samples with a filtered version, keeping
  // the original around so a different filter (or None) can be applied
  // later without reloading. No-op if the curve isn't on this plot.
  void setCurveTransform(const QString& name, const ULogTransformSpec& spec);
  ULogTransformSpec curveTransform(const QString& name) const;

  void addCurve(const QString& name, const std::shared_ptr<const ULogCurveData>& data);
  void removeCurve(const QString& name);

  // Curves a restored layout named that the open log does not have.
  // They are held here undrawn and written straight back out when the
  // layout is saved again, so that opening a log without a signal does
  // not throw the arrangement away: one detour through an ArduPilot log
  // used to cost every curve on every plot, permanently, and going back
  // to the original log came up empty.
  void setUnresolvedCurves(const QJsonArray& curves, bool wasXY);
  QJsonArray unresolvedCurves() const { return _unresolved; }
  bool unresolvedWasXY() const { return _unresolvedXY; }
  // Curve colours are assigned automatically as curves are added; this
  // overrides one, and the choice is kept in the saved layout.
  void setCurveColor(const QString& name, const QColor& color);
  QColor curveColor(const QString& name) const;

  // Showing and hiding a curve without removing it: double-clicking its
  // line (or its legend row) toggles this, so one signal can be taken out
  // of a crowded plot and put back without losing its colour, its filter
  // or its place in a saved layout.
  void setCurveHidden(const QString& name, bool hidden);
  bool isCurveHidden(const QString& name) const;
  void clearCurves();
  bool hasCurve(const QString& name) const;
  int curveCount() const { return _curves.size(); }
  QStringList curveNames() const;

  // Full extent of visible curves, or of the hidden curves if all are hidden.
  // Returns an empty rectangle if there are no samples.
  QRectF dataBounds() const;

  // X range currently displayed. Setting it is how the owning grid keeps
  // every plot's time axis in sync.
  double viewXMin() const { return _xMin; }
  double viewXMax() const { return _xMax; }
  void setViewXRange(double xMin, double xMax);

  bool zoomToFit();

  // Vertical time cursor, shared across plots by the owning grid.
  void setTrackerTime(double t, bool visible);
  // The replay position, which is a different thing from the mouse
  // tracker: it is driven by playback rather than by the pointer, so it
  // is drawn as a thick red line that cannot be confused with the thin
  // dashed line following the cursor. XY plots show a dot on each trajectory.
  void setReplayMarker(double t, bool visible);

  void setSelected(bool selected);

  // Set by the grid when this plot is the one filling it. The plot itself
  // does not resize anything - it only needs to know so its context menu
  // offers the way back, and so the state is visible on the plot.
  void setMaximized(bool maximized);
  bool isMaximized() const { return _maximized; }

  // Floating readout beside the cursor listing every curve's name and its
  // value at the hovered time. On by default; the checkbox in the plot
  // toolbar turns it off. New plots (from a split or a restored layout)
  // pick up whatever the toolbar last set, via the shared default.
  void setValueTooltipEnabled(bool enabled);
  bool valueTooltipEnabled() const { return _valueTooltip; }
  static void setValueTooltipDefault(bool enabled) { s_valueTooltipDefault = enabled; }
  static bool valueTooltipDefault() { return s_valueTooltipDefault; }

signals:
  // Emitted only for user-driven changes (zoom/pan), not for
  // setViewXRange(), so the grid can broadcast without feedback loops.
  void viewXRangeChangedByUser(double xMin, double xMax);
  void trackerMovedByUser(double t);
  void timeClicked(double t);
  void splitRequested(Qt::Orientation orientation);
  void closeRequested();
  // "Fill the grid with me", or "put me back" when already filling it.
  // The grid owns the tiling, so it does the work.
  void maximizeRequested();
  void selected();
  // The window owns the parsed data, so it resolves these names to curve
  // data and calls addCurve().
  void curvesDropped(const QStringList& curveNames);
  // Right-drag of two curves: names are [xAxisCurve, yAxisCurve].
  void xyCurveDropped(const QStringList& curveNames);

protected:
  void paintEvent(QPaintEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void leaveEvent(QEvent* event) override;
  void changeEvent(QEvent* event) override;
  void contextMenuEvent(QContextMenuEvent* event) override;
  void dragEnterEvent(QDragEnterEvent* event) override;
  void dragMoveEvent(QDragMoveEvent* event) override;
  void dropEvent(QDropEvent* event) override;

private:
  struct Curve
  {
    QString name;
    QColor color;
    // `data` is what gets drawn; `sourceData` is the unfiltered original,
    // kept so a filter can be changed or removed later.
    std::shared_ptr<const ULogCurveData> data;
    std::shared_ptr<const ULogCurveData> sourceData;
    ULogTransformSpec transform;  // type == None when unfiltered
    // [x, y] source names, on an XY curve only - its own `name` is the
    // combined "y  vs  x" label, which resolves to no logged signal.
    QStringList xySources;
    // Hidden curves keep their place in the legend (dimmed, so they can be
    // brought back) but are not drawn, not auto-scaled to, and not listed
    // in the hover readout - see setCurveHidden().
    bool hidden = false;

    // Decimation result for the current view, reused across repaints.
    // Moving the time tracker repaints every plot on every mouse move, so
    // without this the (O(samples)) decimation pass would rerun constantly
    // for data that hasn't changed.
    QPolygonF cachedPoly;
    QVector<int> segmentStarts;  // XY only, one entry per run of finite coordinate pairs.
    bool cacheValid = false;
    bool cacheDecimated = false;
  };

  // Drops every curve's cached polyline (and the layer built from them) -
  // called whenever the view window or the canvas size changes.
  void invalidateCurveCache();

  // Repaint request for anything driven by input: pan, zoom, the tracker,
  // the replay marker. A mouse can deliver several hundred move events a
  // second, and each one repaints this pane and every other pane sharing
  // the time axis; painting them all at input rate builds a backlog that
  // is felt as the view lagging behind the cursor. This coalesces the
  // requests into at most one repaint per frame, and stretches the frame
  // when a pane is slow to draw, so the queue can never run ahead of what
  // the machine can render. Structural changes (curves added, colours,
  // style) still call update() directly - they are rare and must show up
  // at once.
  void scheduleUpdate();

  // Everything that does not move with the pointer - background, grid,
  // axis labels and the curves themselves - is painted once into a pixmap
  // and blitted on later repaints. Moving the time tracker repaints every
  // plot in the grid on every mouse move, and restroking thousands of
  // polyline segments per plot per move is what made the window feel
  // stuck; blitting a pixmap costs nothing by comparison.
  void ensureStaticLayer(const QRectF& canvas);
  // `bands` comes back holding the curves whose dense min/max band is
  // rasterized afterwards, once the painter has released the image.
  void paintStaticLayer(QPainter& painter, const QRectF& canvas, QVector<int>& bands);
  // Writes the grid and a decimated curve's min/max band straight into the
  // layer's pixels - see the definitions for why neither is left to
  // QPainter.
  static void rasterizeGrid(QImage& image, const QVector<double>& xPixels, const QVector<double>& yPixels,
                            const QColor& colour, const QRectF& canvas, qreal dpr);
  static void rasterizeBand(QImage& image, const QPolygonF& poly, const QColor& colour, const QRectF& canvas,
                            qreal dpr);

  QRectF canvasRect() const;
  // Width of the Y tick-label strip for the current view - wide enough for
  // labels the view's precision needs (a latitude axis needs a lot).
  int leftMargin(const QFontMetrics& metrics, int canvasHeight) const;
  void recomputeYRange();
  double xToPixel(double x, const QRectF& canvas) const;
  double yToPixel(double y, const QRectF& canvas) const;
  double pixelToX(double px, const QRectF& canvas) const;
  double pixelToY(double py, const QRectF& canvas) const;

  // Reduces a curve to at most ~2 points per horizontal pixel by keeping
  // only the min and max value within each pixel column - visually
  // identical to drawing every sample, but bounded by plot width instead
  // of by sample count.
  // Returns true if decimation actually kicked in (i.e. the curve was
  // denser than the canvas), which the painter uses to decide whether
  // antialiasing is worth its cost.
  bool decimate(const ULogCurveData& data, const QRectF& canvas, QPolygonF& out) const;
  void seekXY(const QPoint& pos, const QRectF& canvas);
  void drawXYReplay(QPainter& p, const QRectF& canvas) const;
  void projectXYCurve(Curve& curve, const QRectF& canvas) const;
  // Asks for a colour and applies it - from the context menu, or from a
  // click on the curve's legend row.
  void pickCurveColor(const QString& name);
  int legendRowAt(const QPoint& pos) const;
  // Index of the visible curve whose drawn line passes within a few
  // pixels of `pos`, or -1. Hit-tests the cached polylines, so it is what
  // is on screen that gets picked rather than what the data says.
  int curveLineAt(const QPoint& pos) const;
  // Draws the floating name/value box beside the cursor - see
  // setValueTooltipEnabled().
  void drawValueTooltip(QPainter& painter, const QRectF& canvas) const;

  static QColor colorForIndex(int index);
  static void niceTicks(double lo, double hi, int maxTicks, QVector<double>& ticks);

  QVector<Curve> _curves;

  double _xMin = 0.0;
  double _xMax = 1.0;
  double _yMin = 0.0;
  double _yMax = 1.0;
  bool _autoY = true;

  bool _panning = false;
  bool _rubberBand = false;
  QPoint _dragStart;
  QPoint _dragCurrent;

  double _trackerTime = 0.0;
  bool _trackerVisible = false;
  double _replayTime = 0.0;
  bool _replayVisible = false;

  // Cursor position and whether it is over the canvas, for the hover
  // value box.
  QPoint _hoverPos;
  bool _hovering = false;
  bool _valueTooltip = s_valueTooltipDefault;
  // App-wide default so a split or a restored plot matches the toolbar
  // toggle without every creation site having to remember to set it.
  static bool s_valueTooltipDefault;

  bool _selected = false;
  bool _maximized = false;
  CurveStyle _style = Lines;
  bool _isXY = false;

  // See setUnresolvedCurves().
  QJsonArray _unresolved;
  bool _unresolvedXY = false;

  // View/canvas the cached polylines were built for.
  double _cacheXMin = 0.0;
  double _cacheXMax = 0.0;
  double _cacheYMin = 0.0;
  double _cacheYMax = 0.0;
  QRectF _cacheCanvas;

  // See ensureStaticLayer().
  QImage _layer;
  bool _layerDirty = true;

  // Set when a pan or zoom has moved the X window: the auto-scaled Y
  // range is then recomputed once, in the next repaint, rather than on
  // every input event. See setViewXRange().
  bool _yDirty = false;

  // See scheduleUpdate().
  QElapsedTimer _sinceLastPaint;
  qint64 _lastPaintMs = 0;
  bool _updatePending = false;
};
