#include "ulog_plot_tabs.h"
#include "screen_scaling.h"
#include "ulog_plot_grid.h"
#include "ulog_plot_widget.h"

#include <QTabWidget>
#include <QTabBar>
#include <QVBoxLayout>
#include <QPushButton>
#include <QInputDialog>

ULogPlotTabs::ULogPlotTabs(QWidget* parent) : QWidget(parent)
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);

  _tabs = new QTabWidget(this);
  _tabs->setTabsClosable(true);
  _tabs->setMovable(true);
  layout->addWidget(_tabs);

  // "+" lives in the tab bar's corner, like PlotJuggler's add-tab button.
  auto* addButton = new QPushButton("+", this);
  addButton->setFixedSize(ScreenScaling::scaled(26), ScreenScaling::scaled(22));
  addButton->setToolTip("Add a new plot tab");
  connect(addButton, &QPushButton::clicked, this, [this]() { addTab(); });
  _tabs->setCornerWidget(addButton, Qt::TopRightCorner);

  connect(_tabs, &QTabWidget::currentChanged, this, &ULogPlotTabs::currentGridChanged);
  connect(_tabs, &QTabWidget::tabCloseRequested, this, &ULogPlotTabs::closeTab);
  connect(_tabs->tabBar(), &QTabBar::tabBarDoubleClicked, this, &ULogPlotTabs::renameTab);

  addTab();
}

ULogPlotGrid* ULogPlotTabs::addTab(const QString& name)
{
  auto* grid = new ULogPlotGrid(this);
  connect(grid, &ULogPlotGrid::timeSelected, this, &ULogPlotTabs::timeSelected);
  connect(grid, &ULogPlotGrid::curvesDropped, this,
          [this](ULogPlotWidget* target, const QStringList& names) { emit curvesDropped(target, names); });
  connect(grid, &ULogPlotGrid::xyCurveDropped, this,
          [this](ULogPlotWidget* target, const QStringList& names) { emit xyCurveDropped(target, names); });

  const QString label = name.isEmpty() ? QString("tab%1").arg(++_tabCounter) : name;
  const int index = _tabs->addTab(grid, label);
  _tabs->setCurrentIndex(index);
  return grid;
}

void ULogPlotTabs::closeTab(int index)
{
  // Always keep one tab, mirroring the single-plot rule inside a grid.
  if (_tabs->count() <= 1)
  {
    if (auto* grid = gridAt(0))
    {
      grid->resetToSinglePlot();
    }
    return;
  }
  QWidget* page = _tabs->widget(index);
  _tabs->removeTab(index);
  page->deleteLater();
}

void ULogPlotTabs::renameTab(int index)
{
  if (index < 0)
  {
    return;
  }
  bool ok = false;
  const QString name =
      QInputDialog::getText(this, "Rename Tab", "Tab name:", QLineEdit::Normal, _tabs->tabText(index), &ok);
  if (ok && !name.trimmed().isEmpty())
  {
    _tabs->setTabText(index, name.trimmed());
  }
}

ULogPlotGrid* ULogPlotTabs::currentGrid() const
{
  return qobject_cast<ULogPlotGrid*>(_tabs->currentWidget());
}

ULogPlotGrid* ULogPlotTabs::gridAt(int index) const
{
  return qobject_cast<ULogPlotGrid*>(_tabs->widget(index));
}

int ULogPlotTabs::tabCount() const
{
  return _tabs->count();
}

QString ULogPlotTabs::tabName(int index) const
{
  return _tabs->tabText(index);
}

void ULogPlotTabs::setTabName(int index, const QString& name)
{
  if (index >= 0 && index < _tabs->count() && !name.isEmpty())
  {
    _tabs->setTabText(index, name);
  }
}

ULogPlotWidget* ULogPlotTabs::activePlot() const
{
  ULogPlotGrid* grid = currentGrid();
  return grid ? grid->activePlot() : nullptr;
}

void ULogPlotTabs::resetToSingleTab()
{
  while (_tabs->count() > 0)
  {
    QWidget* page = _tabs->widget(0);
    _tabs->removeTab(0);
    page->deleteLater();
  }
  _tabCounter = 0;
  addTab();
}
