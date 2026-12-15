#pragma once

#include <QString>
#include <QVector>

class QFrame;
class QPalette;
class QWidget;

// Commercial light theme for the Athena main window, matching the Figma
// "Athena · Vehicle Inspector" design with selectable popular background
// color presets, elevated white rounded cards, soft recessed sub-surfaces,
// brand blue (#1b59f8), emerald status/command accents (#12a165 / #15804f),
// and crisp alert semantics (#e51837 / #b45309).
//
// Scoped to the main window's root widget (#athenaRoot) so standalone tool
// windows opened from the sidebar keep their own native styling.
namespace AppTheme
{
enum class BackgroundPreset
{
  MintSage = 0,
  CyberBlue,
  CarbonObsidian,
  QuantumViolet,
  DeepTeal,
  TitaniumGray,
  ChampagneGold,
};

struct PresetInfo
{
  BackgroundPreset preset;
  const char* id;
  const char* label;
  const char* canvasBg;       // QSS background (solid or linear gradient)
  const char* windowColorHex; // QPalette::Window fallback
  const char* headerBg;
  const char* headerTextHex;
  const char* sidebarBg;
  const char* sidebarTextHex;
  const char* sidebarMutedHex;
  const char* sidebarNavTextHex;
  const char* sidebarHoverBg;
  const char* sidebarStatusBg;
  const char* swatchHex;
  const char* dividerHex;
  const char* cardBorderHex;
  const char* subCardHex;
  const char* accentHex;
  const char* accentHoverHex;
  const char* accentSoftBg;
  const char* accentSoftBorder;
  bool darkChrome;
};

const QVector<PresetInfo>& presets();
const PresetInfo& presetInfo(BackgroundPreset preset);
BackgroundPreset presetFromId(const QString& id);
QString presetId(BackgroundPreset preset);

QPalette lightPalette(BackgroundPreset preset = BackgroundPreset::MintSage);
QString styleSheet(BackgroundPreset preset = BackgroundPreset::MintSage);

void apply(QWidget* root, BackgroundPreset preset = BackgroundPreset::MintSage);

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
