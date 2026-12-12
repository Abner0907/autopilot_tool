#include "screen_scaling.h"

#include <QAbstractItemView>
#include <QApplication>
#include <QComboBox>
#include <QEvent>
#include <QFont>
#include <QGraphicsProxyWidget>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QGuiApplication>
#include <QMainWindow>
#include <QMenu>
#include <QPainter>
#include <QRect>
#include <QScreen>
#include <QScrollArea>
#include <QScrollBar>
#include <QSize>
#include <QVBoxLayout>
#include <QWidget>
#include <QtMath>

namespace
{
// The window size the desktop layout was laid out against - the panels'
// font sizes and minimum heights are all chosen to fit inside this.
constexpr int kDesignWidth = 900;
constexpr int kDesignHeight = 700;
// Below this, text stops being readable and touch targets get too small,
// so a very small screen scrolls rather than shrinking further. A phone in
// portrait (roughly 390x850 logical pixels) lands on this floor.
constexpr qreal kMinScale = 0.45;
// A screen smaller than this isn't a real display environment (a headless
// server's 1x1 stub, a platform plugin that hasn't got geometry yet) - the
// caller's configured size is a better answer than anything derived from
// it.
constexpr int kMinPlausibleScreenEdge = 240;
// Fonts shrink more gently than the layout: below this the UI is unusable
// regardless of how little room there is.
constexpr qreal kMinFontScale = 0.7;
constexpr qreal kMinFontPointSize = 6.0;

// Smallest usable minimum size for a window's content. minimumSizeHint() can
// legitimately be 0 for a widget that is happy to be squashed; scaling
// against 0 would divide by zero below.
constexpr int kMinContentEdge = 1;

// The logical size the content has to be laid out at for nothing to be
// clipped or scrolled. Anything smaller than the design size is rounded up
// to it, so the phone shows the same proportions the desktop does rather
// than a cramped variant of the layout.
QSize contentNaturalSize(QWidget* content, const QSize& designSize)
{
  // sizeHint, not minimumSizeHint: the minimum is the size at which Qt
  // stops shrinking a widget, which for scrollable content is well below
  // the size at which all of it is visible.
  QSize natural = content->sizeHint().expandedTo(content->minimumSizeHint()).expandedTo(content->minimumSize());

  // A QScrollArea reports its own small hint - scrolling is exactly what it
  // exists to do - so asking it would defeat the purpose. What matters is
  // the size its contents need in order not to scroll, and that is the size
  // a resizable scroll area lays its inner widget out at.
  if (auto* area = qobject_cast<QScrollArea*>(content))
  {
    if (QWidget* inner = area->widget())
    {
      const int frame = 2 * area->frameWidth();
      const QSize innerNatural =
          inner->sizeHint().expandedTo(inner->minimumSizeHint()).expandedTo(inner->minimumSize());
      natural = natural.expandedTo(innerNatural + QSize(frame, frame));
    }
  }

  return natural.expandedTo(designSize).expandedTo(QSize(kMinContentEdge, kMinContentEdge));
}

// Keeps dialogs, windows, popups (context menus, combo box dropdowns) and
// tooltips out of the QGraphicsScene, enables per-menu scrolling, and keeps
// combo popups / menus fully visible on screen.
//
// Why per-menu stylesheet instead of an app-wide QProxyStyle:
// Wrapping QApplication::style() in a QProxyStyle on Windows breaks
// QStyleSheetStyle background-color rendering on QPushButton (e.g. the
// green Quick Command buttons fall back to unstyled native gray). Setting
// `QMenu { menu-scrollable: 1; }` on individual QMenu instances during
// Polish leaves QApplication::style() untouched while still giving every
// context menu and submenu built-in scrolling on small screens.
//
// Why popups must bypass the proxy too:
// 1. A popup embedded in QGraphicsProxyWidget is hard-clipped to the
//    QGraphicsView viewport, so right-click menus or combo dropdowns near
//    the bottom or right edge of a fitted window lose their lower/right
//    options completely.
// 2. When a QComboBox lives inside a QGraphicsProxyWidget, Qt's own
//    QComboBox::showPopup() takes a GraphicsView branch that skips screen
//    flipping (opening upward when near the bottom) and screen clamping,
//    even when the popup itself bypasses the proxy.
//
// The BypassGraphicsProxyWidget flag has to be set before Qt decides to
// embed the child, which happens inside QWidget's constructor - so we set it
// in ChildAdded (and also on any pre-existing children before scene->addWidget).
// On Show, we ensure every QComboBox popup fits on screen (expanding narrow
// dropdowns to show full item text, flipping upward when space below is
// tight, and clamping to the monitor's available geometry) and ensure every
// QMenu stays inside the screen's available geometry.
class WindowPopupGuard : public QObject
{
public:
  static void install()
  {
    static WindowPopupGuard* instance = nullptr;
    if (!instance && qApp)
    {
      instance = new WindowPopupGuard(qApp);
      qApp->installEventFilter(instance);
    }
  }

  static bool shouldBypassProxy(Qt::WindowType type)
  {
    return type == Qt::Dialog || type == Qt::Window || type == Qt::Popup || type == Qt::ToolTip;
  }

  static void markExistingChildrenForBypass(QWidget* root)
  {
    if (!root)
    {
      return;
    }
    const auto children = root->findChildren<QWidget*>();
    for (QWidget* w : children)
    {
      if (shouldBypassProxy(w->windowType()))
      {
        w->overrideWindowFlags(w->windowFlags() | Qt::BypassGraphicsProxyWidget);
      }
    }
  }

protected:
  bool eventFilter(QObject* watched, QEvent* event) override
  {
    if (event->type() == QEvent::ChildAdded && watched->isWidgetType())
    {
      QObject* child = static_cast<QChildEvent*>(event)->child();
      if (child->isWidgetType() && static_cast<QWidget*>(watched)->window()->graphicsProxyWidget())
      {
        auto* widget = static_cast<QWidget*>(child);
        if (shouldBypassProxy(widget->windowType()))
        {
          // overrideWindowFlags(), not setWindowFlags(): the widget is still
          // being constructed, and setWindowFlags() would re-parent it.
          widget->overrideWindowFlags(widget->windowFlags() | Qt::BypassGraphicsProxyWidget);
        }
      }
    }
    else if (event->type() == QEvent::Polish && watched->isWidgetType())
    {
      if (auto* menu = qobject_cast<QMenu*>(watched))
      {
        if (!menu->styleSheet().contains("menu-scrollable"))
        {
          const QString existing = menu->styleSheet();
          menu->setStyleSheet(existing.isEmpty() ? QStringLiteral("QMenu { menu-scrollable: 1; }")
                                                 : existing + QStringLiteral("\nQMenu { menu-scrollable: 1; }"));
        }
      }
    }
    else if (event->type() == QEvent::Show && watched->isWidgetType())
    {
      auto* widget = static_cast<QWidget*>(watched);
      if (widget->windowType() == Qt::Popup && !widget->graphicsProxyWidget())
      {
        if (auto* menu = qobject_cast<QMenu*>(widget))
        {
          clampMenuToScreen(menu);
        }
        else if (auto* combo = qobject_cast<QComboBox*>(widget->parentWidget()))
        {
          if (combo->view() && widget == combo->view()->window())
          {
            fitComboPopup(widget, combo);
          }
        }
      }
    }
    return QObject::eventFilter(watched, event);
  }

private:
  using QObject::QObject;

  static QRect availableScreenFor(const QPoint& globalPos)
  {
    QScreen* screen = QGuiApplication::screenAt(globalPos);
    if (!screen)
    {
      screen = QGuiApplication::primaryScreen();
    }
    return screen ? screen->availableGeometry() : QRect();
  }

  static void fitComboPopup(QWidget* popup, QComboBox* combo)
  {
    const QPoint comboTopLeft = combo->mapToGlobal(QPoint(0, 0));
    const QPoint comboBottomRight = combo->mapToGlobal(combo->rect().bottomRight());
    const QRect avail = availableScreenFor(comboTopLeft);
    if (!avail.isValid())
    {
      return;
    }

    const bool insideProxy = combo->window() && combo->window()->graphicsProxyWidget() != nullptr;
    const bool overlayPopupStyle =
        combo->style() && combo->style()->styleHint(QStyle::SH_ComboBox_Popup, nullptr, combo) != 0;

    const int scaledWidth = qMax(1, comboBottomRight.x() - comboTopLeft.x() + 1);
    int contentWidth = scaledWidth;
    if (QAbstractItemView* view = combo->view())
    {
      const QFontMetrics fm = view->fontMetrics();
      const int limit = qMin(combo->count(), 500);
      int itemWidth = 0;
      for (int i = 0; i < limit; ++i)
      {
        itemWidth = qMax(itemWidth, fm.horizontalAdvance(combo->itemText(i)));
      }
      if (combo->count() > 0 && combo->count() <= 200)
      {
        itemWidth = qMax(itemWidth, view->sizeHintForColumn(0));
      }
      if (itemWidth > 0)
      {
        const int sbWidth = view->verticalScrollBar() ? view->verticalScrollBar()->sizeHint().width() : 16;
        const QMargins pm = popup->contentsMargins();
        const int extra = 2 * view->frameWidth() + pm.left() + pm.right() + sbWidth + 24;
        contentWidth = qMax(contentWidth, itemWidth + extra);
      }
    }
    const int width = qMin(avail.width(), contentWidth);

    if (overlayPopupStyle && !insideProxy)
    {
      QRect g = popup->geometry();
      g.setWidth(qMax(g.width(), width));
      if (g.width() > avail.width())
      {
        g.setWidth(avail.width());
      }
      if (g.height() > avail.height())
      {
        g.setHeight(avail.height());
      }
      if (g.right() > avail.right())
      {
        g.moveRight(avail.right());
      }
      if (g.left() < avail.left())
      {
        g.moveLeft(avail.left());
      }
      if (g.bottom() > avail.bottom())
      {
        g.moveBottom(avail.bottom());
      }
      if (g.top() < avail.top())
      {
        g.moveTop(avail.top());
      }
      if (g != popup->geometry())
      {
        popup->setGeometry(g);
      }
      return;
    }

    const int spaceBelow = qMax(0, avail.bottom() - comboBottomRight.y());
    const int spaceAbove = qMax(0, comboTopLeft.y() - avail.top());
    const int desiredHeight = qMax(1, popup->height());

    int y = comboBottomRight.y() + 1;
    int height = desiredHeight;
    if (desiredHeight <= spaceBelow)
    {
      y = comboBottomRight.y() + 1;
      height = desiredHeight;
    }
    else if (desiredHeight <= spaceAbove)
    {
      y = comboTopLeft.y() - desiredHeight;
      height = desiredHeight;
    }
    else if (spaceAbove > spaceBelow)
    {
      height = qMax(1, spaceAbove);
      y = avail.top();
    }
    else
    {
      height = qMax(1, spaceBelow);
      y = comboBottomRight.y() + 1;
    }

    height = qMin(height, avail.height());
    if (y + height - 1 > avail.bottom())
    {
      y = avail.bottom() - height + 1;
    }
    if (y < avail.top())
    {
      y = avail.top();
    }

    int x = comboTopLeft.x();
    if (x + width - 1 > avail.right())
    {
      x = avail.right() - width + 1;
    }
    if (x < avail.left())
    {
      x = avail.left();
    }

    popup->setGeometry(x, y, width, height);
  }

  static void clampMenuToScreen(QMenu* menu)
  {
    const QRect avail = availableScreenFor(menu->pos());
    if (!avail.isValid())
    {
      return;
    }
    QRect g = menu->geometry();
    if (g.height() > avail.height())
    {
      g.setHeight(avail.height());
    }
    if (g.width() > avail.width())
    {
      g.setWidth(avail.width());
    }
    if (g.bottom() > avail.bottom())
    {
      g.moveBottom(avail.bottom());
    }
    if (g.top() < avail.top())
    {
      g.moveTop(avail.top());
    }
    if (g.right() > avail.right())
    {
      g.moveRight(avail.right());
    }
    if (g.left() < avail.left())
    {
      g.moveLeft(avail.left());
    }
    if (g != menu->geometry())
    {
      menu->setGeometry(g);
    }
  }
};

// Hosts the desktop layout at its natural (desktop) logical size and draws
// it through a uniform scale transform, so a phone screen shows the same UI
// the desktop does, just smaller - every font, box and gap shrunk by the
// same factor.
//
// This exists because shrinking fonts and paddings (see
// applyApplicationScaling) cannot actually guarantee a fit: a large part of
// every widget's minimum size comes from its content (text lengths, table
// columns, explicit minimum heights), which does not shrink proportionally
// with the font. Past a certain point the layout stops getting smaller and
// the leftovers have to scroll - which is precisely what a phone user ends
// up doing. A geometric transform has no such floor: the content is laid
// out at a size that is known to fit it, and the transform maps that
// rectangle onto whatever the screen happens to be.
class ProportionalFitView : public QGraphicsView
{
public:
  ProportionalFitView(QWidget* content, const QSize& designSize, QGraphicsView::ViewportUpdateMode updateMode,
                      QWidget* parent)
    : QGraphicsView(parent), _content(content), _designSize(designSize)
  {
    setFrameShape(QFrame::NoFrame);
    // The content is always scaled to fit, so scrollbars would never have
    // anything to scroll - and their width would eat into the fit.
    setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    // Without smoothing, downscaled text and the attitude indicator's arcs
    // alias badly - this is the difference between "small" and "unreadable".
    setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing | QPainter::SmoothPixmapTransform);
    // The scene rect is kept exactly equal to the content rect in refit(),
    // so the view must anchor to it rather than centering leftover space.
    setAlignment(Qt::AlignLeft | Qt::AlignTop);
    setTransformationAnchor(QGraphicsView::NoAnchor);
    // See the two installers for which mode each path uses and why.
    setViewportUpdateMode(updateMode);

    auto* scene = new QGraphicsScene(this);
    setScene(scene);
    WindowPopupGuard::markExistingChildrenForBypass(content);
    // addWidget() requires an unparented widget; both installers hand over
    // ownership of `content` before constructing this view.
    _proxy = scene->addWidget(content);
    WindowPopupGuard::install();

    // Content laid out once at startup is not content laid out forever: a
    // vehicle connecting fills in real values where placeholders ("--")
    // were - a GPS module's status, a UUID, a firmware string - and those
    // are often wider than the placeholder they replace. When that growth
    // bubbles up to make `content`'s own size hint bigger, Qt posts it a
    // LayoutRequest (the normal way a widget tree tells its top level "I
    // need more room"), which is refit()'s cue to measure again - without
    // this, the newly-arrived text is simply clipped at whatever edge the
    // startup fit happened to end at, and the window looks complete only
    // for as long as it is showing nothing but placeholders.
    _content->installEventFilter(this);
  }

protected:
  void resizeEvent(QResizeEvent* event) override
  {
    QGraphicsView::resizeEvent(event);
    refit();
  }

  void showEvent(QShowEvent* event) override
  {
    QGraphicsView::showEvent(event);
    // The first resize can arrive before the content has been polished, so
    // its minimum size hint is only trustworthy from here on.
    refit();
  }

  bool eventFilter(QObject* watched, QEvent* event) override
  {
    if (watched == _content && event->type() == QEvent::LayoutRequest)
    {
      refit();
    }
    return QGraphicsView::eventFilter(watched, event);
  }

private:
  void refit()
  {
    const QSize viewSize = viewport()->size();
    if (viewSize.isEmpty())
    {
      return;
    }

    const QSize minimum = contentNaturalSize(_content, _designSize);
    const qreal factor = qMin(qMin(qreal(viewSize.width()) / minimum.width(), qreal(viewSize.height()) / minimum.height()),
                              qreal(1.0));

    setTransform(QTransform::fromScale(factor, factor));

    // Laying the content out at exactly the viewport's size in scene
    // coordinates (rather than at `minimum`) means it fills the screen
    // edge to edge instead of sitting letterboxed inside it: the axis that
    // isn't the binding one hands its slack to the stretchy panels, exactly
    // as maximizing the window on the desktop does. It is never smaller
    // than `minimum`, since `factor` was derived from it.
    const QSize logical(qMax(minimum.width(), qFloor(viewSize.width() / factor)),
                        qMax(minimum.height(), qFloor(viewSize.height() / factor)));
    _proxy->resize(logical);
    scene()->setSceneRect(QRectF(QPointF(0, 0), QSizeF(logical)));
  }

  QWidget* _content;
  QSize _designSize;
  QGraphicsProxyWidget* _proxy = nullptr;
};

// Takes the scroll containers back out of a window's contents. They exist
// only to work around the desktop problem of a window whose combined
// minimum size exceeds the screen; inside the fit view that problem cannot
// arise - the content is laid out in a scene at whatever size it needs, and
// the transform is what makes it land on screen - so leaving them in would
// only reintroduce the scrolling this mode exists to eliminate.
//
// Only QScrollArea is unwrapped. Widgets that scroll because scrolling is
// their job (the console's QTextEdit, the parameter table) are
// QAbstractScrollAreas, not QScrollAreas, and are deliberately left alone.
QWidget* removeScrollContainers(QWidget* content)
{
  // The content itself may be the scroll area (a QMainWindow whose central
  // widget is one), in which case its inner widget becomes the content.
  if (auto* area = qobject_cast<QScrollArea*>(content))
  {
    if (area->widgetResizable() && area->widget())
    {
      // takeWidget() hands back an unparented widget - exactly what the
      // scene needs.
      content = area->takeWidget();
      delete area;
    }
  }

  // Nested ones (a window that scrolls one panel of its layout) get spliced
  // out of the layout they sit in. replaceWidget() searches recursively.
  if (QLayout* layout = content->layout())
  {
    const auto areas = content->findChildren<QScrollArea*>();
    for (auto* area : areas)
    {
      if (!area->widgetResizable() || !area->widget())
      {
        continue;
      }
      QWidget* inner = area->takeWidget();
      QLayoutItem* replaced = layout->replaceWidget(area, inner);
      if (!replaced)
      {
        // Not in this layout after all - put it back rather than dropping
        // the panel on the floor.
        area->setWidget(inner);
        continue;
      }
      delete replaced;
      delete area;
    }
  }

  return content;
}

// Moves a window's existing contents inside a ProportionalFitView. Called
// once, on the window's first show: the windows that ask for this do so from
// their constructor, before they have built their layout.
void installProportionalFit(QWidget* window, const QSize& designSize, QGraphicsView::ViewportUpdateMode updateMode)
{
  if (auto* mainWindow = qobject_cast<QMainWindow*>(window))
  {
    // takeCentralWidget() hands back an unparented widget, which is what
    // the scene needs.
    QWidget* content = mainWindow->takeCentralWidget();
    if (!content)
    {
      return;
    }
    content = removeScrollContainers(content);
    mainWindow->setCentralWidget(new ProportionalFitView(content, designSize, updateMode, mainWindow));
    return;
  }

  QLayout* existingLayout = window->layout();
  if (!existingLayout)
  {
    return;
  }

  // Handing an already-installed layout to another widget is supported:
  // QWidget::setLayout() detaches it from its previous widget and reparents
  // every widget it manages to the new one. That leaves `window` free to
  // take the layout holding the view.
  auto* content = new QWidget;
  content->setLayout(existingLayout);
  content = removeScrollContainers(content);

  auto* outerLayout = new QVBoxLayout(window);
  outerLayout->setContentsMargins(0, 0, 0, 0);
  outerLayout->addWidget(new ProportionalFitView(content, designSize, updateMode, window));
}

// Defers installProportionalFit() to the window's first show, then gets out
// of the way.
class ProportionalFitInstaller : public QObject
{
public:
  ProportionalFitInstaller(QWidget* window, const QSize& designSize,
                           QGraphicsView::ViewportUpdateMode updateMode = QGraphicsView::FullViewportUpdate)
    : QObject(window), _designSize(designSize), _updateMode(updateMode)
  {
    window->installEventFilter(this);
  }

protected:
  bool eventFilter(QObject* watched, QEvent* event) override
  {
    if (event->type() == QEvent::Show && watched == parent())
    {
      watched->removeEventFilter(this);
      installProportionalFit(qobject_cast<QWidget*>(watched), _designSize, _updateMode);
      deleteLater();
    }
    return QObject::eventFilter(watched, event);
  }

private:
  QSize _designSize;
  QGraphicsView::ViewportUpdateMode _updateMode;
};
}  // namespace

bool ScreenScaling::availableScreenSize(QSize& size)
{
  const QScreen* screen = QGuiApplication::primaryScreen();
  if (!screen)
  {
    return false;
  }

  // availableGeometry() excludes the task bar / system bars, which is what a
  // window can actually occupy. Some platforms report it empty before the
  // first window exists, so fall back to the full geometry.
  QSize candidate = screen->availableGeometry().size();
  if (candidate.width() < kMinPlausibleScreenEdge || candidate.height() < kMinPlausibleScreenEdge)
  {
    candidate = screen->geometry().size();
  }
  if (candidate.width() < kMinPlausibleScreenEdge || candidate.height() < kMinPlausibleScreenEdge)
  {
    return false;
  }

  size = candidate;
  return true;
}

bool ScreenScaling::usesProportionalFit()
{
  static const bool enabled = []()
  {
    // The manual override is the escape hatch for exercising the old
    // shrink-the-font path on a desktop, so it turns this off.
    if (!qEnvironmentVariableIsEmpty("ATHENA_UI_SCALE"))
    {
      return false;
    }
    if (qEnvironmentVariableIntValue("ATHENA_NO_FIT") != 0)
    {
      return false;
    }
    // Escape hatch for checking the phone layout on a desktop:
    // ATHENA_FORCE_FIT=1 ./Athena, then resize the window
    // to a phone-shaped rectangle.
    if (qEnvironmentVariableIntValue("ATHENA_FORCE_FIT") != 0)
    {
      return true;
    }

    QSize available;
    if (!availableScreenSize(available))
    {
      return false;
    }
    return available.width() < kDesignWidth || available.height() < kDesignHeight;
  }();
  return enabled;
}

qreal ScreenScaling::scale()
{
  // In proportional-fit mode the view transform does all the shrinking, and
  // it can only reproduce the desktop's proportions if the widgets are laid
  // out at their desktop sizes. So every other adaptation here - smaller
  // fonts, trimmed padding, stacked rows - switches off: scale() is 1.0,
  // which makes isCompact() false and turns scaled() into the identity.
  if (usesProportionalFit())
  {
    return qreal(1.0);
  }


  // Screens don't change size while the app runs, and every widget asks for
  // this during construction, so compute it once. The primary screen is
  // used rather than a per-widget one: on Android there is only one, and on
  // desktop the difference doesn't matter for picking font sizes.
  static const qreal factor = []()
  {
    // Escape hatch for checking the small-screen layout on a desktop:
    // ATHENA_UI_SCALE=0.5 ./Athena
    bool overrideValid = false;
    const qreal overrideScale = qgetenv("ATHENA_UI_SCALE").toDouble(&overrideValid);
    if (overrideValid && overrideScale > 0.0)
    {
      return qBound(kMinScale, overrideScale, qreal(1.0));
    }

    QSize available;
    if (!availableScreenSize(available))
    {
      // Environment check failed - behave exactly as the app did before any
      // of this existed and use the sizes the code configures.
      return qreal(1.0);
    }

    const qreal fit = qMin(qreal(available.width()) / kDesignWidth, qreal(available.height()) / kDesignHeight);
    return qBound(kMinScale, fit, qreal(1.0));
  }();
  return factor;
}

int ScreenScaling::scaled(int px)
{
  return qMax(1, qRound(px * scale()));
}

bool ScreenScaling::isCompact()
{
  return scale() < 1.0;
}

bool ScreenScaling::preferVerticalStacking()
{
  // Never in proportional-fit mode. Re-arranging the panels into a single
  // column would buy scale on a portrait screen (~43% instead of ~23%), but
  // it is no longer the desktop's layout - and showing the desktop layout,
  // just smaller, is the whole point of that mode. Only the legacy
  // shrink-the-font path, which cannot scale the layout down on its own,
  // trades the arrangement away for room.
  if (usesProportionalFit())
  {
    return false;
  }
  if (!isCompact())
  {
    return false;
  }

  QSize available;
  if (!availableScreenSize(available))
  {
    return false;
  }
  return available.height() > available.width();
}

void ScreenScaling::applyApplicationScaling(QApplication& app)
{
  // Applied on every screen (not just compact ones): keeps all context menus
  // scrollable and native, and clamps combo box dropdowns / menus to the
  // screen without replacing QApplication::style().
  WindowPopupGuard::install();

  if (!isCompact())
  {
    return;
  }

  // Widget size hints come mostly from font metrics, so this - not the
  // handful of explicit pixel constants - is what decides whether the
  // layout fits. Shrink more gently than the layout scale so text stays
  // legible.
  const qreal fontScale = qMax(scale(), kMinFontScale);
  QFont font = app.font();
  if (font.pointSizeF() > 0)
  {
    font.setPointSizeF(qMax(kMinFontPointSize, font.pointSizeF() * fontScale));
  }
  else if (font.pixelSize() > 0)
  {
    font.setPixelSize(qMax(6, qRound(font.pixelSize() * fontScale)));
  }
  app.setFont(font);

  // Default widget padding is generous enough that it alone can push a
  // phone-sized layout past the screen; the frame/scrollbar sizes matter
  // for the same reason.
  app.setStyleSheet(QString("QPushButton { padding: %1px %2px; }"
                            "QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox { padding: %3px %1px; }"
                            "QCheckBox, QRadioButton { spacing: %1px; }"
                            "QGroupBox { margin-top: %2px; }"
                            "QScrollBar:vertical { width: %4px; }"
                            "QScrollBar:horizontal { height: %4px; }")
                        .arg(scaled(2))
                        .arg(scaled(6))
                        .arg(scaled(1))
                        .arg(scaled(12)));
}

void ScreenScaling::applyPreferredSize(QWidget* window, int preferredWidth, int preferredHeight)
{
  if (usesProportionalFit())
  {
    // The window takes the whole screen and its contents are scaled onto
    // it, so the preferred size becomes the layout's design size rather
    // than a window size.
    new ProportionalFitInstaller(window, QSize(preferredWidth, preferredHeight));

    QSize screen;
    if (availableScreenSize(screen))
    {
      window->resize(screen);
      window->setWindowState(window->windowState() | Qt::WindowMaximized);
    }
    return;
  }

  QSize available;
  if (!availableScreenSize(available))
  {
    // Environment check failed - keep the configured size.
    window->resize(preferredWidth, preferredHeight);
    return;
  }

  if (preferredWidth > available.width() || preferredHeight > available.height())
  {
    // Opening larger than the screen would push the window's own controls
    // (and on Android everything below the fold) out of reach, so take the
    // usable area instead and let the content scroll.
    window->resize(available);
    window->setWindowState(window->windowState() | Qt::WindowMaximized);
    return;
  }

  window->resize(preferredWidth, preferredHeight);
}

void ScreenScaling::fitContentToWindow(QWidget* window, int designWidth, int designHeight)
{
  if (usesProportionalFit())
  {
    // Small screen: the fit and the maximized window are what
    // applyPreferredSize already does there.
    applyPreferredSize(window, designWidth, designHeight);
    return;
  }

  const QSize designSize(designWidth, designHeight);

  // The size the content needs for nothing to be cut off, measured before
  // it is moved into the fit view (where a QMainWindow's central widget
  // is still the scroll area the window was built with).
  QWidget* content = window;
  if (auto* mainWindow = qobject_cast<QMainWindow*>(window))
  {
    if (mainWindow->centralWidget())
    {
      content = mainWindow->centralWidget();
    }
  }
  content->ensurePolished();
  QSize natural = contentNaturalSize(content, designSize);
  if (content != window)
  {
    // Whatever the window keeps around its central widget (a QMainWindow's
    // own margins, and any tool, menu or status bars it has).
    natural += window->sizeHint().expandedTo(window->minimumSizeHint()) - content->sizeHint();
  }

  // A little room over the measured size. The fit view re-measures the
  // content once its scroll container has been taken out, and that comes
  // back a few pixels larger - enough to scale everything by 0.998, which
  // resamples every glyph for nothing. The slack goes to the stretchy
  // panels instead; the fit never enlarges content past 1:1.
  constexpr int kFitSlack = 24;
  natural += QSize(kFitSlack, kFitSlack);

  // Partial repaints, not the whole viewport per change. The main window
  // is where the live telemetry is - the attitude indicator alone repaints
  // for every ATTITUDE, 50 times a second over USB - and redrawing a
  // desktop-sized window through the scale transform for each of those
  // took a quarter to a third of a core and started dropping messages on
  // a large screen. The view maps each widget's dirty rectangle through
  // the transform itself, so only that corner is redrawn.
  new ProportionalFitInstaller(window, designSize, QGraphicsView::SmartViewportUpdate);

  QSize available;
  if (!availableScreenSize(available))
  {
    // No screen to measure: open at the content's own size and let the fit
    // view shrink it if the window manager has other ideas.
    window->resize(natural);
    return;
  }

  if (natural.width() > available.width() || natural.height() > available.height())
  {
    // More than the screen can show at full size - take the whole usable
    // area, and the fit view scales the content onto it.
    window->resize(available);
    window->setWindowState(window->windowState() | Qt::WindowMaximized);
    return;
  }

  window->resize(natural);
}
