#include "ulog_plot_grid.h"
#include "ulog_plot_widget.h"

#include "ulog_transform_spec.h"

#include <QSplitter>
#include <QVBoxLayout>
#include <QJsonArray>
#include <algorithm>
#include <limits>

ULogPlotGrid::ULogPlotGrid(QWidget* parent) : QWidget(parent)
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);

  ULogPlotWidget* first = createPlot();
  _root = first;
  layout->addWidget(_root);
  setActivePlot(first);
}

ULogPlotWidget* ULogPlotGrid::createPlot()
{
  auto* plot = new ULogPlotWidget(this);
  registerPlot(plot);
  return plot;
}

void ULogPlotGrid::registerPlot(ULogPlotWidget* plot)
{
  _plots.append(plot);

  connect(plot, &ULogPlotWidget::viewXRangeChangedByUser, this,
          [this, plot](double xMin, double xMax) { broadcastXRange(plot, xMin, xMax); });
  connect(plot, &ULogPlotWidget::trackerMovedByUser, this,
          [this, plot](double t) {
            broadcastTracker(plot, t);
            emit timeSelected(t, false);
          });
  connect(plot, &ULogPlotWidget::timeClicked, this, [this](double t) { emit timeSelected(t, true); });
  connect(plot, &ULogPlotWidget::splitRequested, this,
          [this, plot](Qt::Orientation o) { splitPlot(plot, o); });
  connect(plot, &ULogPlotWidget::closeRequested, this, [this, plot]() { closePlot(plot); });
  connect(plot, &ULogPlotWidget::maximizeRequested, this, [this, plot]() { toggleMaximize(plot); });
  connect(plot, &ULogPlotWidget::selected, this, [this, plot]() { setActivePlot(plot); });
  connect(plot, &ULogPlotWidget::curvesDropped, this,
          [this, plot](const QStringList& names) { emit curvesDropped(plot, names); });
  connect(plot, &ULogPlotWidget::xyCurveDropped, this,
          [this, plot](const QStringList& names) { emit xyCurveDropped(plot, names); });
}

void ULogPlotGrid::setActivePlot(ULogPlotWidget* plot)
{
  if (_activePlot == plot)
  {
    return;
  }
  if (_activePlot)
  {
    _activePlot->setSelected(false);
  }
  _activePlot = plot;
  if (_activePlot)
  {
    _activePlot->setSelected(true);
  }
}

void ULogPlotGrid::broadcastXRange(ULogPlotWidget* source, double xMin, double xMax)
{
  if (_syncing || source->isXYPlot())
  {
    return;
  }
  _syncing = true;
  for (ULogPlotWidget* p : _plots)
  {
    // An XY plot's X axis is a signal value, not time - syncing it to the
    // time window would be meaningless.
    if (p != source && !p->isXYPlot())
    {
      p->setViewXRange(xMin, xMax);
    }
  }
  _syncing = false;
}

void ULogPlotGrid::broadcastTracker(ULogPlotWidget* source, double t)
{
  if (_syncing)
  {
    return;
  }
  _syncing = true;
  for (ULogPlotWidget* p : _plots)
  {
    if (p != source && !p->isXYPlot())
    {
      p->setTrackerTime(t, true);
    }
  }
  _syncing = false;
}

// Filling the grid with one plot, and putting it back.
//
// The tile tree is not rebuilt: the plot is lifted out of its splitter
// into the grid's own layout and the whole tree is hidden behind it, so
// every other plot keeps its curves, its view and its place. Where it came
// from is remembered here rather than searched for on the way back, since
// by then it is no longer in the tree to be found.
void ULogPlotGrid::toggleMaximize(ULogPlotWidget* plot)
{
  if (!plot)
  {
    return;
  }
  if (_maximizedPlot == plot)
  {
    restoreFromMaximized();
    return;
  }
  // Maximizing a second plot puts the first one back first, so there is
  // only ever one thing lifted out of the tree.
  if (_maximizedPlot)
  {
    restoreFromMaximized();
  }

  auto* parent = qobject_cast<QSplitter*>(plot->parentWidget());
  if (!parent || !_root)
  {
    return;  // a lone plot already fills the grid
  }

  _maximizedParent = parent;
  _maximizedIndex = parent->indexOf(plot);
  _maximizedParentSizes = parent->sizes();
  _maximizedPlot = plot;

  layout()->removeWidget(_root);
  _root->hide();
  // addWidget() reparents the plot out of its splitter; going through
  // setParent(nullptr) first would flash it as a top-level window.
  layout()->addWidget(plot);
  plot->show();
  plot->setMaximized(true);

  setActivePlot(plot);
}

void ULogPlotGrid::restoreFromMaximized()
{
  if (!_maximizedPlot)
  {
    return;
  }

  ULogPlotWidget* plot = _maximizedPlot;
  QSplitter* parent = _maximizedParent;
  const int index = _maximizedIndex;
  const QList<int> sizes = _maximizedParentSizes;

  // Cleared first: closePlot() and the like consult this, and they can be
  // reached from the calls below.
  _maximizedPlot = nullptr;
  _maximizedParent = nullptr;
  _maximizedIndex = -1;
  _maximizedParentSizes.clear();

  plot->setMaximized(false);
  layout()->removeWidget(plot);

  if (parent)
  {
    parent->insertWidget(index, plot);  // reparents back into the tiling
    parent->setSizes(sizes);
  }
  else if (!_root)
  {
    // Its splitter is gone (the layout was replaced while maximized), so
    // the plot is all there is left to show.
    _root = plot;
  }

  if (_root)
  {
    layout()->addWidget(_root);
    _root->show();
  }
  plot->show();
}

// Gives every pane of a splitter the same share of it.
//
// QSplitter keeps ratios rather than absolute sizes, so equal numbers are
// enough; the actual extent is only used to pick numbers big enough that
// per-pane minimum sizes do not distort them. Before the first layout the
// splitter has no size yet, hence the fallback.
void ULogPlotGrid::equalizeSplitter(QSplitter* splitter)
{
  const int count = splitter->count();
  if (count <= 0)
  {
    return;
  }
  const int extent = (splitter->orientation() == Qt::Horizontal) ? splitter->width() : splitter->height();
  const int share = (extent > count) ? extent / count : 1000;

  QList<int> sizes;
  sizes.reserve(count);
  for (int i = 0; i < count; ++i)
  {
    sizes.append(share);
  }
  splitter->setSizes(sizes);
}

void ULogPlotGrid::splitPlot(ULogPlotWidget* plot, Qt::Orientation orientation)
{
  auto* newPlot = createPlot();
  // The new pane starts on the same time window, so a split doesn't
  // momentarily desynchronize the shared X axis.
  newPlot->setViewXRange(plot->viewXMin(), plot->viewXMax());

  auto* parentSplitter = qobject_cast<QSplitter*>(plot->parentWidget());

  // Splitting the same way as the row (or column) the plot already sits
  // in adds a sibling to it rather than nesting a splitter inside its
  // slot. Nesting is what made every further split halve one pane instead
  // of resharing the row: three plots came out 1/2, 1/4, 1/4 rather than
  // thirds. As siblings they divide the row evenly however many there
  // are.
  if (parentSplitter && parentSplitter->orientation() == orientation)
  {
    parentSplitter->insertWidget(parentSplitter->indexOf(plot) + 1, newPlot);
    equalizeSplitter(parentSplitter);
    setActivePlot(newPlot);
    return;
  }

  // Splitting across the grain still nests: a column inside a row is the
  // only way to express it.
  auto* splitter = new QSplitter(orientation, this);
  splitter->setChildrenCollapsible(false);

  if (_root == plot)
  {
    // Splitting the only/topmost plot: the splitter becomes the new root.
    layout()->removeWidget(plot);
    splitter->addWidget(plot);
    splitter->addWidget(newPlot);
    _root = splitter;
    layout()->addWidget(splitter);
  }
  else
  {
    if (!parentSplitter)
    {
      delete splitter;
      closePlot(newPlot);
      return;
    }
    const int index = parentSplitter->indexOf(plot);
    // The parent's own proportions are restored afterwards: only the slot
    // being split changes, so the other panes of that row keep their size.
    const QList<int> sizes = parentSplitter->sizes();

    splitter->addWidget(plot);  // reparents out of parentSplitter
    splitter->addWidget(newPlot);
    parentSplitter->insertWidget(index, splitter);
    parentSplitter->setSizes(sizes);
  }

  equalizeSplitter(splitter);
  setActivePlot(newPlot);
}

void ULogPlotGrid::closePlot(ULogPlotWidget* plot)
{
  // Always keep at least one plot; closing the last one just empties it.
  if (_plots.size() <= 1)
  {
    plot->clearCurves();
    return;
  }

  auto* parentSplitter = qobject_cast<QSplitter*>(plot->parentWidget());
  _plots.removeAll(plot);
  if (_activePlot == plot)
  {
    _activePlot = nullptr;
  }

  if (!parentSplitter)
  {
    plot->deleteLater();
  }
  else
  {
    plot->setParent(nullptr);
    plot->deleteLater();

    // A splitter left holding a single widget is redundant - promote that
    // widget into the splitter's place, so repeated split/close cycles
    // don't pile up degenerate one-child splitters.
    if (parentSplitter->count() == 1)
    {
      QWidget* survivor = parentSplitter->widget(0);
      if (_root == parentSplitter)
      {
        layout()->removeWidget(parentSplitter);
        survivor->setParent(this);
        _root = survivor;
        layout()->addWidget(survivor);
      }
      else if (auto* grandparent = qobject_cast<QSplitter*>(parentSplitter->parentWidget()))
      {
        const int index = grandparent->indexOf(parentSplitter);
        const QList<int> sizes = grandparent->sizes();
        grandparent->insertWidget(index, survivor);  // reparents survivor
        grandparent->setSizes(sizes);
      }
      parentSplitter->setParent(nullptr);
      parentSplitter->deleteLater();
    }
  }

  if (!_activePlot && !_plots.isEmpty())
  {
    setActivePlot(_plots.first());
  }
}

void ULogPlotGrid::clearAllCurves()
{
  for (ULogPlotWidget* p : _plots)
  {
    p->clearCurves();
  }
}

void ULogPlotGrid::zoomAllToFit()
{
  double start = std::numeric_limits<double>::infinity();
  double end = -start;
  for (ULogPlotWidget* p : _plots)
  {
    if (p->zoomToFit() && !p->isXYPlot())
    {
      start = std::min(start, p->viewXMin());
      end = std::max(end, p->viewXMax());
    }
  }
  // Use the full shared time range. An empty or shorter selected plot
  // must not shrink the time window of the other plots that just fitted.
  if (end > start)
  {
    for (ULogPlotWidget* p : _plots)
    {
      if (!p->isXYPlot())
      {
        p->setViewXRange(start, end);
      }
    }
  }
}

void ULogPlotGrid::resetToSinglePlot()
{
  // Tear the whole tree down and start over - simplest way to guarantee no
  // plot survives holding curves from a previously loaded file.
  for (ULogPlotWidget* p : _plots)
  {
    p->clearCurves();
  }
  _plots.clear();
  _activePlot = nullptr;

  if (_root)
  {
    layout()->removeWidget(_root);
    _root->setParent(nullptr);
    _root->deleteLater();
    _root = nullptr;
  }

  ULogPlotWidget* first = createPlot();
  _root = first;
  layout()->addWidget(first);
  setActivePlot(first);
}

// ---------------------------------------------------------------------
// Layout persistence
// ---------------------------------------------------------------------

namespace
{
// The [x, y] pair one saved XY curve was built from. Current layouts hold
// it as {"x", "y"}; the two older spellings - a "y  vs  x" label, and the
// pair split across two {"name"} entries (already joined by xyEntries())
// - are read back rather than dropped.
QStringList xyPairFromJson(const QJsonObject& c)
{
  if (c.contains("x") && c.contains("y"))
  {
    return { c["x"].toString(), c["y"].toString() };
  }
  const QString name = c["name"].toString();
  if (name.contains("  vs  "))
  {
    const QStringList halves = name.split("  vs  ");
    if (halves.size() == 2)
    {
      return { halves[1], halves[0] };  // stored as y vs x
    }
  }
  return {};
}

// One entry per XY curve. A layout written when a plot held a single XY
// curve stored its pair as two separate {"name"} entries, so that shape is
// folded back into one {"x", "y"} entry here.
QJsonArray xyEntries(const QJsonArray& curves)
{
  if (curves.size() == 2 && !curves[0].toObject().contains("x") &&
      !curves[0].toObject()["name"].toString().contains("  vs  "))
  {
    QJsonObject pair;
    pair["x"] = curves[0].toObject()["name"].toString();
    pair["y"] = curves[1].toObject()["name"].toString();
    return QJsonArray{ pair };
  }
  return curves;
}
}  // namespace

QJsonObject ULogPlotGrid::nodeToJson(QWidget* node) const
{
  QJsonObject obj;
  if (auto* plot = qobject_cast<ULogPlotWidget*>(node))
  {
    obj["type"] = "plot";
    obj["style"] = static_cast<int>(plot->curveStyle());
    obj["xmin"] = plot->viewXMin();
    obj["xmax"] = plot->viewXMax();
    obj["xy"] = plot->isXYPlot() || plot->unresolvedWasXY();

    QJsonArray curves;
    // An XY curve is drawn under a "y  vs  x" label, which resolves to
    // nothing on the way back in - what has to be recorded is the pair it
    // was built from, one entry per curve on the plot.
    if (plot->isXYPlot())
    {
      for (const QStringList& pair : plot->xySourcePairs())
      {
        QJsonObject c;
        c["x"] = pair[0];
        c["y"] = pair[1];
        curves.append(c);
      }
      // Pairs a previous log could not supply, kept so the layout still
      // describes them - see setUnresolvedCurves().
      for (const QJsonValue& pending : plot->unresolvedCurves())
      {
        curves.append(pending);
      }
      obj["curves"] = curves;
      return obj;
    }

    for (const QString& name : plot->curveNames())
    {
      QJsonObject c;
      c["name"] = name;
      c["color"] = plot->curveColor(name).name();
      // Only written when true, so an ordinary layout file is unchanged.
      if (plot->isCurveHidden(name))
      {
        c["hidden"] = true;
      }
      const ULogTransformSpec spec = plot->curveTransform(name);
      if (spec.type != ULogTransformSpec::None)
      {
        c["filter"] = static_cast<int>(spec.type);
        c["dt"] = spec.dt;
        c["samples"] = spec.samples;
        c["timeOffset"] = spec.timeOffset;
        c["scale"] = spec.scale;
        c["valueOffset"] = spec.valueOffset;
        c["timeShift"] = spec.timeShift;
        c["threshold"] = spec.threshold;
      }
      curves.append(c);
    }
    // Curves the open log does not have go back out exactly as they came
    // in, so the layout still describes them for the next log.
    for (const QJsonValue& pending : plot->unresolvedCurves())
    {
      curves.append(pending);
    }
    obj["curves"] = curves;
    return obj;
  }

  if (auto* splitter = qobject_cast<QSplitter*>(node))
  {
    obj["type"] = "splitter";
    obj["orientation"] = (splitter->orientation() == Qt::Horizontal) ? "horizontal" : "vertical";
    QJsonArray sizes;
    for (int sz : splitter->sizes())
    {
      sizes.append(sz);
    }
    obj["sizes"] = sizes;
    QJsonArray children;
    for (int i = 0; i < splitter->count(); ++i)
    {
      children.append(nodeToJson(splitter->widget(i)));
    }
    obj["children"] = children;
  }
  return obj;
}

QJsonObject ULogPlotGrid::saveLayout() const
{
  QJsonObject obj;
  if (_root)
  {
    obj["root"] = nodeToJson(_root);
  }
  return obj;
}

QWidget* ULogPlotGrid::nodeFromJson(const QJsonObject& obj, const CurveResolver& resolver)
{
  const QString type = obj["type"].toString();

  if (type == "splitter")
  {
    const Qt::Orientation orientation =
        (obj["orientation"].toString() == "vertical") ? Qt::Vertical : Qt::Horizontal;
    auto* splitter = new QSplitter(orientation, this);
    splitter->setChildrenCollapsible(false);

    for (const QJsonValue& child : obj["children"].toArray())
    {
      if (QWidget* w = nodeFromJson(child.toObject(), resolver))
      {
        splitter->addWidget(w);
      }
    }

    QList<int> sizes;
    for (const QJsonValue& v : obj["sizes"].toArray())
    {
      sizes.append(v.toInt());
    }
    if (sizes.size() == splitter->count())
    {
      splitter->setSizes(sizes);
    }
    return splitter;
  }

  // Default (and "plot") case.
  ULogPlotWidget* plot = createPlot();
  plot->setCurveStyle(static_cast<ULogPlotWidget::CurveStyle>(obj["style"].toInt()));

  const QJsonArray curves = obj["curves"].toArray();
  const bool wasXY = obj["xy"].toBool();
  // Whatever this log cannot supply is handed back to the plot rather
  // than dropped, so the arrangement outlives a log that lacks it.
  QJsonArray unresolved;

  if (wasXY)
  {
    // Rebuilding an XY curve needs both source signals combined, which
    // only the window can do - ask it via the same path a right-drag uses,
    // once per recorded pair.
    for (const QJsonValue& v : xyEntries(curves))
    {
      const QStringList pair = xyPairFromJson(v.toObject());
      const int before = plot->curveNames().size();
      if (pair.size() == 2)
      {
        emit xyCurveDropped(plot, pair);
      }
      if (plot->curveNames().size() == before)
      {
        // One of the two signals is missing, so there is no XY curve to
        // draw - keep the pair for a log that has both.
        for (const QString& name : pair)
        {
          resolver(name);  // so the window can report it
        }
        unresolved.append(v);
      }
    }
  }
  else
  {
    for (const QJsonValue& v : curves)
    {
      const QJsonObject c = v.toObject();
      const QString name = c["name"].toString();
      if (auto data = resolver(name))
      {
        plot->addCurve(name, data);
        if (c.contains("color"))
        {
          plot->setCurveColor(name, QColor(c["color"].toString()));
        }
        if (c["hidden"].toBool())
        {
          plot->setCurveHidden(name, true);
        }
        if (c.contains("filter"))
        {
          ULogTransformSpec spec;
          spec.type = static_cast<ULogTransformSpec::Type>(c["filter"].toInt());
          spec.dt = c["dt"].toDouble();
          spec.samples = c["samples"].toInt(10);
          spec.timeOffset = c["timeOffset"].toBool();
          spec.scale = c["scale"].toDouble(1.0);
          spec.valueOffset = c["valueOffset"].toDouble();
          spec.timeShift = c["timeShift"].toDouble();
          spec.threshold = c["threshold"].toDouble(3.0);
          plot->setCurveTransform(name, spec);
        }
      }
      else
      {
        unresolved.append(v);
      }
    }
  }
  plot->setUnresolvedCurves(unresolved, wasXY);

  const double xMin = obj["xmin"].toDouble();
  const double xMax = obj["xmax"].toDouble();
  if (xMax > xMin)
  {
    plot->setViewXRange(xMin, xMax);
  }
  return plot;
}

void ULogPlotGrid::restoreLayout(const QJsonObject& obj, const CurveResolver& resolver)
{
  if (!obj.contains("root"))
  {
    return;
  }

  // Tear the current tree down first (resetToSinglePlot leaves exactly one
  // plot, which is then replaced by the restored tree).
  resetToSinglePlot();
  QWidget* old = _root;
  _plots.clear();
  _activePlot = nullptr;
  if (old)
  {
    layout()->removeWidget(old);
    old->setParent(nullptr);
    old->deleteLater();
  }

  _root = nodeFromJson(obj["root"].toObject(), resolver);
  layout()->addWidget(_root);

  if (!_plots.isEmpty())
  {
    setActivePlot(_plots.first());
  }
}
