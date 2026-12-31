#pragma once

#include <QWidget>
#include <QStringList>

class QTabWidget;
class ULogPlotGrid;
class ULogPlotWidget;

// Tabbed set of plot grids, modeled on PlotJuggler's TabbedPlotWidget:
// each tab holds its own independently-tiled ULogPlotGrid, so several
// unrelated groups of signals can be kept side by side and switched
// between. "+" adds a tab, each tab has a close button, and double
// clicking a tab renames it.
class ULogPlotTabs : public QWidget
{
  Q_OBJECT
public:
  explicit ULogPlotTabs(QWidget* parent = nullptr);

  ULogPlotGrid* currentGrid() const;
  ULogPlotWidget* activePlot() const;

  ULogPlotGrid* addTab(const QString& name = QString());
  int tabCount() const;
  ULogPlotGrid* gridAt(int index) const;
  QString tabName(int index) const;
  void setTabName(int index, const QString& name);

  // Drops every tab and starts over with a single empty one - used when a
  // new file is loaded, and as the first step of restoring a layout.
  void resetToSingleTab();

signals:
  void currentGridChanged();
  void timeSelected(double seconds, bool clicked);
  void curvesDropped(ULogPlotWidget* target, const QStringList& curveNames);
  void xyCurveDropped(ULogPlotWidget* target, const QStringList& curveNames);

private:
  void closeTab(int index);
  void renameTab(int index);

  QTabWidget* _tabs;
  int _tabCounter = 0;
};
