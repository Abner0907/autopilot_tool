#pragma once

#include <QWidget>
#include <QMap>
#include <QVector>
#include <QPointF>
#include <QElapsedTimer>
#include <QStringList>

// Mime type carrying a newline-separated list of "<msgid>\t<fieldName>"
// entries when dragging fields from the Inspector's field table onto a
// plot - the same drag-to-plot model PlotJuggler uses instead of a
// per-row "target plot" selector.
const char* inspectorCurveMimeType();

// Live scrolling time-series plot for the MAVLink Inspector: a rolling
// window, one colored curve per series, auto-scaling Y.
//
// Drawing goes through the same path as the ULog viewer's plot (see
// plot_render.h) so both look and behave like PlotJuggler: min/max
// decimation instead of one polyline point per sample, a cosmetic pen on
// dense curves, "nice" 1/2/5 axis ticks, and the same selectable line
// styles. Self-painted with QPainter rather than depending on Qwt or
// PlotJuggler, neither of which is a dependency of this project.
class PlotWidget : public QWidget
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

  explicit PlotWidget(QWidget* parent = nullptr);

  // Adds (or re-colors, if it already exists) a named series.
  void addSeries(const QString& name);
  void removeSeries(const QString& name);
  void clearSeries();

  // Appends one sample at the current time for the given series (addSeries
  // must have been called for it first).
  void pushSample(const QString& name, double value);

  void setTimeWindowSecs(double secs) { _timeWindowSecs = secs; }
  double timeWindowSecs() const { return _timeWindowSecs; }

  void setCurveStyle(CurveStyle style);
  CurveStyle curveStyle() const { return _style; }

  QStringList seriesNames() const { return _series.keys(); }

signals:
  // Fields dropped onto this plot; the window resolves them and calls
  // addSeries() for this particular plot.
  void curvesDropped(const QStringList& payload);
  // Emitted when a curve is removed through the context menu, so the
  // window can stop sampling into it.
  void curveRemovedByUser(const QString& seriesName);

protected:
  void paintEvent(QPaintEvent* event) override;
  void contextMenuEvent(QContextMenuEvent* event) override;
  void dragEnterEvent(QDragEnterEvent* event) override;
  void dragMoveEvent(QDragMoveEvent* event) override;
  void dropEvent(QDropEvent* event) override;

private:
  struct Series
  {
    QColor color;
    QVector<QPointF> samples;  // x = seconds since _clock started, sorted
  };

  static QColor colorForIndex(int index);
  QRectF canvasRect() const;

  QElapsedTimer _clock;
  QMap<QString, Series> _series;
  double _timeWindowSecs = 30.0;
  CurveStyle _style = Lines;
};
