#pragma once

#include <QtGlobal>

class QApplication;
class QSize;
class QWidget;

// Screen-size adaptation for a layout that was designed against a ~900x700
// desktop window. On phone/tablet screens (Android in particular) that
// design doesn't fit: windows opened at their desktop size extend past the
// screen edges, and the panels' font sizes and minimum heights add up to
// more than the screen has. Everything here is derived from the screen's
// usable area, so the same binary adapts instead of needing a separate
// small-screen layout.
//
// Every entry point degrades to "use the size the code asked for" when the
// display environment can't be queried (no QScreen yet, a headless/bogus
// geometry): adapting is best-effort, never a precondition for the app
// coming up.
namespace ScreenScaling
{
// Usable area of the screen the app will open on. Returns false - leaving
// `size` untouched - when the environment doesn't report a plausible
// screen, which is the signal for callers to keep their configured size.
bool availableScreenSize(QSize& size);

// true when the screen is too small for the desktop layout and the app
// therefore lays its windows out at their desktop size and scales that
// rectangle geometrically onto the screen (see applyPreferredSize), rather
// than shrinking fonts and paddings and letting the remainder scroll.
//
// This is the mode a phone runs in: it is the only one that can guarantee
// the whole UI is on screen at once, because a widget's minimum size is
// mostly driven by its content rather than by its font. In this mode
// scale() is 1.0 - the transform, not the individual size constants, does
// the shrinking - so isCompact() is false and scaled() is the identity.
bool usesProportionalFit();

// Factor to apply to sizes chosen for the desktop layout: 1.0 on a normal
// desktop screen (and whenever availableScreenSize() fails), shrinking
// towards kMinScale as the screen gets smaller than the design size.
// Computed once, on first use.
qreal scale();

// `px` scaled by scale(), never rounding down to 0.
int scaled(int px);

// true when scale() < 1, i.e. the screen is too small for the desktop
// layout at its natural size.
bool isCompact();

// true when rows that sit side by side on the desktop should stack
// vertically instead: a compact screen that is taller than it is wide (a
// phone in portrait). On a compact but landscape screen the columns are
// kept, since there height is the scarce axis, not width.
bool preferVerticalStacking();

// Applies scale() to the whole application: shrinks the default font, which
// is what most of the layout's size hints are actually derived from (the
// explicit pixel constants are secondary), and on a compact screen installs
// a stylesheet that trims widget padding. Call once, right after
// constructing QApplication and before creating any window.
void applyApplicationScaling(QApplication& app);

// Sizes a not-yet-shown top-level window: its preferred (desktop) size when
// that fits on screen, otherwise the usable area with the maximized state
// set, so a window never opens larger than the screen it's on. Falls back
// to the preferred size if the screen can't be queried. Call before show().
void applyPreferredSize(QWidget* window, int preferredWidth, int preferredHeight);

// Makes everything in `window` visible at once, whatever size the window
// is: its content is laid out at the size it needs and drawn through a
// uniform scale onto the window, the same proportional fit a phone gets
// (see usesProportionalFit), so nothing is clipped at the right or bottom
// and the layout keeps its shape. Resizing the window re-fits; content is
// never enlarged past its natural size, only shrunk when the window is too
// small for it.
//
// The window is also sized for its content before it first shows: as large
// as the content needs, or the usable screen area (maximized) when the
// content needs more than the screen has. Call before show(), after the
// window has built its layout.
//
// On a screen where usesProportionalFit() already applies, this is the same
// as applyPreferredSize() - the fit is installed either way, never twice.
void fitContentToWindow(QWidget* window, int designWidth, int designHeight);
}  // namespace ScreenScaling
