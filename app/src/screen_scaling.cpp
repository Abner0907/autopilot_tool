#include "screen_scaling.h"

#include <QGuiApplication>
#include <QRect>
#include <QScreen>
#include <QWidget>

namespace
{
// The window size the desktop layout was laid out against - the panels'
// font sizes and minimum heights are all chosen to fit inside this.
constexpr int kDesignWidth = 900;
constexpr int kDesignHeight = 700;
// Below this, text stops being readable and touch targets get too small,
// so a very small screen scrolls rather than shrinking further.
constexpr qreal kMinScale = 0.6;
}  // namespace

qreal ScreenScaling::scale()
{
  // Screens don't change size while the app runs, and every widget asks for
  // this during construction, so compute it once. The primary screen is
  // used rather than a per-widget one: on Android there is only one, and on
  // desktop the difference doesn't matter for picking font sizes.
  static const qreal factor = []()
  {
    const QScreen* screen = QGuiApplication::primaryScreen();
    if (!screen)
    {
      return qreal(1.0);
    }
    const QSize available = screen->availableGeometry().size();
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

void ScreenScaling::applyPreferredSize(QWidget* window, int preferredWidth, int preferredHeight)
{
  const QScreen* screen = QGuiApplication::primaryScreen();
  if (!screen)
  {
    window->resize(preferredWidth, preferredHeight);
    return;
  }

  const QRect available = screen->availableGeometry();
  if (preferredWidth > available.width() || preferredHeight > available.height() || isCompact())
  {
    // Opening larger than the screen would push the window's own controls
    // (and on Android everything below the fold) out of reach, so take the
    // whole available area instead and let the content scroll.
    window->resize(available.size());
    window->setWindowState(window->windowState() | Qt::WindowMaximized);
    return;
  }

  window->resize(preferredWidth, preferredHeight);
}
