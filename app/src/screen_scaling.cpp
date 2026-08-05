#include "screen_scaling.h"

#include <QApplication>
#include <QFont>
#include <QGuiApplication>
#include <QRect>
#include <QScreen>
#include <QSize>
#include <QWidget>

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

qreal ScreenScaling::scale()
{
  // Screens don't change size while the app runs, and every widget asks for
  // this during construction, so compute it once. The primary screen is
  // used rather than a per-widget one: on Android there is only one, and on
  // desktop the difference doesn't matter for picking font sizes.
  static const qreal factor = []()
  {
    // Escape hatch for checking the small-screen layout on a desktop:
    // AUTOPILOT_TOOLS_UI_SCALE=0.5 ./Autopilot_Tools
    bool overrideValid = false;
    const qreal overrideScale = qgetenv("AUTOPILOT_TOOLS_UI_SCALE").toDouble(&overrideValid);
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
