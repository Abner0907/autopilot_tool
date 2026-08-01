#pragma once

#include <QWidget>
#include <QMap>
#include <QVector>
#include <QPointF>
#include <QElapsedTimer>
#include <QStringList>

// Minimal scrolling time-series plot, in the spirit of PlotJuggler's
// timeseries view (a rolling window, one colored curve per series, live
// auto-scaling) but self-painted with QPainter rather than depending on
// PlotJuggler or QtCharts (neither is a dependency of this project).
class PlotWidget : public QWidget
{
  Q_OBJECT
public:
  explicit PlotWidget(QWidget* parent = nullptr);

  // Adds (or re-colors, if it already exists) a named series.
  void addSeries(const QString& name);
  void removeSeries(const QString& name);
  void clearSeries();

  // Appends one sample at the current time for the given series (addSeries
  // must have been called for it first).
  void pushSample(const QString& name, double value);

  void setTimeWindowSecs(double secs) { _timeWindowSecs = secs; }

  QStringList seriesNames() const { return _series.keys(); }

protected:
  void paintEvent(QPaintEvent* event) override;

private:
  struct Series
  {
    QColor color;
    QVector<QPointF> samples;  // x = seconds since _clock started
  };

  static QColor colorForIndex(int index);

  QElapsedTimer _clock;
  QMap<QString, Series> _series;
  double _timeWindowSecs = 30.0;
};
