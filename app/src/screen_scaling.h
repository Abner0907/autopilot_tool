#pragma once

#include <QtGlobal>

class QWidget;

// Screen-size adaptation for a layout that was designed against a ~900x700
// desktop window. On phone/tablet screens (Android in particular) that
// design doesn't fit: windows opened at their desktop size extend past the
// screen edges, and the panels' hardcoded font sizes and minimum heights
// add up to more than the screen has. Everything here is derived from the
// screen's available geometry, so the same binary adapts instead of needing
// a separate small-screen layout.
namespace ScreenScaling
{
// Factor to apply to pixel sizes chosen for the desktop layout: 1.0 on a
// normal desktop screen, shrinking towards 0.6 as the screen gets smaller
// than the design size. Computed once from the primary screen.
qreal scale();

// `px` scaled by scale(), never rounding down to 0.
int scaled(int px);

// true when scale() < 1, i.e. the screen is too small for the desktop
// layout at its natural size.
bool isCompact();

// Sizes a not-yet-shown top-level window: its preferred (desktop) size when
// that fits on screen, otherwise the full available area with the maximized
// state set, so the window never opens larger than the screen it's on.
// Call before show().
void applyPreferredSize(QWidget* window, int preferredWidth, int preferredHeight);
}  // namespace ScreenScaling
