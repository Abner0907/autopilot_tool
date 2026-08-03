#pragma once

#include <QWidget>
#include <QVector>
#include <QJsonObject>
#include <functional>
#include <memory>

struct ULogCurveData;

class QSplitter;
class ULogPlotWidget;

// Tiled container of ULogPlotWidgets, modeled on PlotJuggler's PlotDocker:
// any plot can be split horizontally or vertically into two, and closed
// again, producing an arbitrary tiled layout built from nested QSplitters.
//
// It also owns the two things that make a group of PlotJuggler plots feel
// like one view rather than several independent ones:
//  - a shared X (time) axis: zooming or panning any plot moves them all
//  - a shared time tracker: hovering one plot shows the cursor and the
//    corresponding value on every plot
class ULogPlotGrid : public QWidget
{
  Q_OBJECT
public:
  explicit ULogPlotGrid(QWidget* parent = nullptr);

  // The plot that new curves go to when double-clicked in the tree
  // (last one clicked/dropped on). Never null once constructed.
  ULogPlotWidget* activePlot() const { return _activePlot; }

  QVector<ULogPlotWidget*> plots() const { return _plots; }

  void clearAllCurves();
  void zoomAllToFit();

  // Resets to a single empty plot - used when a new file is loaded, so no
  // plot keeps curves belonging to the previous file.
  void resetToSinglePlot();

signals:
  // Forwarded from whichever plot was dropped on, with that plot as the
  // target, so the window can look the names up and add them.
  void curvesDropped(ULogPlotWidget* target, const QStringList& curveNames);
  void xyCurveDropped(ULogPlotWidget* target, const QStringList& curveNames);

public:
  // Layout persistence. The tile tree, each plot's curves, line style,
  // per-curve filter and view range are captured; restoring asks the
  // caller to resolve curve names back to data, since the grid never owns
  // the parsed log itself.
  using CurveResolver = std::function<std::shared_ptr<const ULogCurveData>(const QString&)>;
  QJsonObject saveLayout() const;
  void restoreLayout(const QJsonObject& obj, const CurveResolver& resolver);

private:
  QJsonObject nodeToJson(QWidget* node) const;
  QWidget* nodeFromJson(const QJsonObject& obj, const CurveResolver& resolver);

  ULogPlotWidget* createPlot();
  void registerPlot(ULogPlotWidget* plot);
  void splitPlot(ULogPlotWidget* plot, Qt::Orientation orientation);
  void closePlot(ULogPlotWidget* plot);
  void setActivePlot(ULogPlotWidget* plot);
  void broadcastXRange(ULogPlotWidget* source, double xMin, double xMax);
  void broadcastTracker(ULogPlotWidget* source, double t);

  QWidget* _root = nullptr;  // either a ULogPlotWidget or a QSplitter
  QVector<ULogPlotWidget*> _plots;
  ULogPlotWidget* _activePlot = nullptr;

  // Guards against the X-sync signal chain re-entering itself when a
  // broadcast updates the other plots.
  bool _syncing = false;
};
