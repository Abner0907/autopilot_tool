#pragma once

#include <QString>

class QFrame;
class QPalette;
class QWidget;

// Commercial light theme for the Athena main window, matching the Figma
// "Athena · Vehicle Inspector" design: #f9f9f9 canvas, white rounded cards
// (#ffffff, border #eff0f6), soft recessed sub-surfaces (#f9fafe), brand blue
// (#1b59f8), emerald status/command accents (#12a165 / #15804f), and crisp
// alert semantics (#e51837 / #b45309).
//
// Scoped to the main window's root widget (#athenaRoot) so standalone tool
// windows opened from the sidebar keep their own native styling.
namespace AppTheme
{
QPalette lightPalette();
QString styleSheet();

void apply(QWidget* root);

// Creates an elevated white rounded card (#ffffff, radius 15px) with a
// lightweight QPainter-rendered drop shadow (no QGraphicsEffect, so it stays
// fast and glitch-free inside QGraphicsProxyWidget / Windows scaling).
QFrame* createCardFrame(QWidget* parent);

// Wraps `content` in a Figma-style elevated white rounded card with a bold
// title header and optional right-side badge/widget.
QFrame* makeCard(const QString& title, QWidget* content, QWidget* parent, QWidget* titleBadge = nullptr,
                 QWidget* headerRight = nullptr, bool showHeaderDivider = true);

// Re-evaluates Qt stylesheet rules after a dynamic property changes.
void repolish(QWidget* widget);

// Status pill stylesheet for the top bar connection pill.
QString connectionPillStyle(bool connected, const QString& colorHint = QString());
}  // namespace AppTheme
