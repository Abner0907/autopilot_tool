#include "app_theme.h"

#include <QColor>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPalette>
#include <QPen>
#include <QRectF>
#include <QStyle>
#include <QVBoxLayout>
#include <QWidget>

namespace
{
AppTheme::BackgroundPreset g_activePreset = AppTheme::BackgroundPreset::MintSage;

const char* const kLightThemeQss = R"QSS(
QWidget#athenaRoot {
  background: __CANVAS__;
  color: #151e23;
}

QLabel {
  color: #151e23;
  font-size: 12px;
  background: transparent;
}
QLabel#pageTitle {
  color: __HEADER_TEXT__;
  font-size: 18px;
  font-weight: 700;
}
QLabel#cardTitle {
  color: #000000;
  font-size: 14px;
  font-weight: 700;
}
QLabel#subSectionTitle {
  color: #6b7280;
  font-size: 11px;
  font-weight: 600;
}
QLabel#dimLabel {
  color: #7b8494;
  font-size: 11px;
}
QLabel#monoBadge {
  color: __ACCENT__;
  background: __ACCENT_SOFT__;
  border-radius: 9px;
  padding: 2px 9px;
  font-size: 11px;
  font-weight: 600;
}
QLabel#subtleBadge {
  color: #4b5563;
  background: rgba(255, 255, 255, 215);
  border: 1px solid __DIVIDER__;
  border-radius: 9px;
  padding: 2px 9px;
  font-size: 11px;
  font-weight: 600;
}

/* ---- Left persistent sidebar (BenchSidebar) ---- */
QFrame#benchSidebar {
  background: __SIDEBAR_BG__;
  border-right: 1px solid __DIVIDER__;
}
QLabel#sidebarBrand {
  color: __SIDEBAR_TEXT__;
  font-size: 15px;
  font-weight: 700;
}
QLabel#sidebarSub {
  color: __SIDEBAR_MUTED__;
  font-size: 11px;
  font-weight: 500;
}
QLabel#sidebarGroup {
  color: __SIDEBAR_MUTED__;
  font-size: 10px;
  font-weight: 700;
  padding-left: 10px;
}
QPushButton#sidebarToggle {
  background: __SIDEBAR_HOVER__;
  border: 1px solid __DIVIDER__;
  border-radius: 8px;
  padding: 4px;
}
QPushButton#sidebarToggle:hover {
  background: __ACCENT_SOFT__;
  border-color: __ACCENT_SOFT_BORDER__;
}
QPushButton#navItem {
  background: transparent;
  border: none;
  border-radius: 11px;
  color: __SIDEBAR_NAV_TEXT__;
  font-size: 13px;
  font-weight: 600;
  padding: 9px 12px;
  text-align: left;
}
QPushButton#navItem:hover {
  background: __SIDEBAR_HOVER__;
  color: __SIDEBAR_TEXT__;
}
QPushButton#navItem[active="true"] {
  background: __ACCENT_SOFT__;
  color: __ACCENT__;
}
QFrame#sidebarStatusCard {
  background: __SIDEBAR_STATUS_BG__;
  border: 1px solid __DIVIDER__;
  border-radius: 14px;
}

/* ---- Top header bar ---- */
QFrame#topHeader {
  background: __HEADER_BG__;
  border-bottom: 1px solid __DIVIDER__;
}
QFrame#themeSwitcher {
  background: rgba(255, 255, 255, 235);
  border: 1px solid __DIVIDER__;
  border-radius: 13px;
}

/* ---- White rounded cards ---- */
QFrame#card {
  background: transparent;
  border: none;
}
QFrame#cardHeaderDivider {
  background: #ebeff6;
  border: none;
}
QFrame#subCard {
  background: __SUBCARD__;
  border: 1px solid #e5e9f2;
  border-radius: 12px;
}
QLabel#subCardHeader {
  color: #151e23;
  font-size: 11px;
  font-weight: 700;
  padding-bottom: 4px;
  border-bottom: 1px solid #eceff6;
}
QFrame#hairline {
  background: #eceff6;
  border: none;
}

/* ---- TopVehicleBar telemetry ---- */
QLabel#metricCaption {
  color: #7b8494;
  font-size: 12px;
  font-weight: 500;
}
QLabel#metricValueBlue {
  color: __ACCENT__;
  font-size: 15px;
  font-weight: 700;
}
QLabel#uuidValue {
  color: __ACCENT__;
  font-size: 12px;
  font-weight: 700;
}

/* ---- Buttons ---- */
QPushButton {
  background: #ffffff;
  color: #151e23;
  border: 1px solid #dce1ee;
  border-radius: 9px;
  padding: 5px 12px;
  font-size: 12px;
  font-weight: 600;
}
QPushButton:hover {
  border-color: #1b59f8;
  color: #1b59f8;
  background: #f8faff;
}
QPushButton:pressed {
  background: #eef3ff;
}
QPushButton:disabled {
  background: #f4f5f9;
  border-color: #eff0f6;
  color: #a1a9b8;
}

QPushButton#primary {
  background: __ACCENT__;
  border: 1px solid __ACCENT__;
  color: #ffffff;
}
QPushButton#primary:hover {
  background: __ACCENT_HOVER__;
  border-color: __ACCENT_HOVER__;
  color: #ffffff;
}
QPushButton#primary:pressed {
  background: __ACCENT_HOVER__;
}
QPushButton#primary:disabled {
  background: #dbe6ff;
  border-color: #dbe6ff;
  color: #8aa7f7;
}

QPushButton#softPrimary {
  background: __ACCENT_SOFT__;
  border: 1px solid __ACCENT_SOFT_BORDER__;
  color: __ACCENT__;
}
QPushButton#softPrimary:hover {
  background: __ACCENT__;
  border-color: __ACCENT__;
  color: #ffffff;
}
QPushButton#softPrimary:disabled {
  background: #f4f5f9;
  border-color: #eff0f6;
  color: #a1a9b8;
}

QPushButton#dangerOutline {
  background: #ffffff;
  border: 1px solid #dce1ee;
  color: #151e23;
}
QPushButton#dangerOutline:hover {
  border-color: #e51837;
  color: #e51837;
  background: #fff5f5;
}
QPushButton#dangerOutline:disabled {
  background: #f4f5f9;
  border-color: #eff0f6;
  color: #a1a9b8;
}

QPushButton#dangerSolid {
  background: #e51837;
  border: 1px solid #e51837;
  color: #ffffff;
  font-weight: 700;
  border-radius: 10px;
  padding: 7px 14px;
}
QPushButton#dangerSolid:hover {
  background: #c8122e;
  border-color: #c8122e;
  color: #ffffff;
}
QPushButton#dangerSolid:disabled {
  background: #f4f5f9;
  border: 1px solid #eff0f6;
  color: #a1a9b8;
}

QPushButton#quickCmd {
  background: #15804f;
  border: none;
  border-radius: 8px;
  color: #ffffff;
  font-size: 12px;
  font-weight: 600;
  padding: 6px 8px;
}
QPushButton#quickCmd:hover {
  background: #106840;
  color: #ffffff;
}
QPushButton#quickCmd:pressed {
  background: #0c5232;
}
QPushButton#quickCmd:disabled {
  background: #c7d9d0;
  color: #f3f7f5;
}

QPushButton#filterTab {
  background: #f5f6fa;
  border: none;
  border-radius: 7px;
  color: #6b7280;
  font-size: 11px;
  font-weight: 600;
  padding: 4px 10px;
}
QPushButton#filterTab:hover {
  color: #000000;
  background: #ebedf5;
}
QPushButton#filterTab[active="true"] {
  background: __ACCENT__;
  color: #ffffff;
}

/* ---- Inputs & dropdowns ---- */
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {
  background: #ffffff;
  color: #151e23;
  border: 1px solid #dce1ee;
  border-radius: 9px;
  padding: 5px 10px;
  font-size: 12px;
  selection-background-color: #1b59f8;
  selection-color: #ffffff;
}
QLineEdit:hover, QSpinBox:hover, QDoubleSpinBox:hover, QComboBox:hover {
  border-color: #b4c3e6;
}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {
  border-color: #1b59f8;
}
QLineEdit:read-only {
  background: #f9fafe;
  color: #6b7280;
}
QLineEdit:disabled, QSpinBox:disabled, QComboBox:disabled {
  background: #f4f5f9;
  border-color: #eff0f6;
  color: #9ca3af;
}

QComboBox {
  padding-right: 26px;
}
QComboBox::drop-down {
  subcontrol-origin: padding;
  subcontrol-position: center right;
  width: 24px;
  border: none;
}
QComboBox::down-arrow {
  image: url(:/icons/chevron_down.png);
  width: 11px;
  height: 11px;
}
QComboBox QAbstractItemView {
  background: #ffffff;
  color: #151e23;
  border: 1px solid #dce1ee;
  border-radius: 8px;
  padding: 4px;
  outline: 0;
  selection-background-color: #eef3ff;
  selection-color: #1b59f8;
}

QSpinBox::up-button, QDoubleSpinBox::up-button {
  subcontrol-origin: border;
  subcontrol-position: top right;
  width: 18px;
  border: none;
}
QSpinBox::down-button, QDoubleSpinBox::down-button {
  subcontrol-origin: border;
  subcontrol-position: bottom right;
  width: 18px;
  border: none;
}
QSpinBox::up-arrow, QDoubleSpinBox::up-arrow {
  image: url(:/icons/chevron_up.png);
  width: 9px;
  height: 9px;
}
QSpinBox::down-arrow, QDoubleSpinBox::down-arrow {
  image: url(:/icons/chevron_down.png);
  width: 9px;
  height: 9px;
}

QCheckBox {
  color: #151e23;
  spacing: 8px;
  font-size: 12px;
  font-weight: 600;
  background: transparent;
}
QCheckBox::indicator {
  width: 16px;
  height: 16px;
  border: 1px solid #cbd5e1;
  border-radius: 5px;
  background: #ffffff;
}
QCheckBox::indicator:hover {
  border-color: #1b59f8;
}
QCheckBox::indicator:checked {
  background: __ACCENT__;
  border-color: __ACCENT__;
  image: url(:/icons/check.png);
}
QCheckBox#dangerCheck::indicator:checked {
  background: #e51837;
  border-color: #e51837;
  image: url(:/icons/check.png);
}
QCheckBox:disabled {
  color: #9ca3af;
}

/* ---- Sliders & Progress ---- */
QSlider::groove:horizontal {
  height: 6px;
  background: #e5eaf4;
  border-radius: 3px;
}
QSlider::sub-page:horizontal {
  background: __ACCENT__;
  border-radius: 3px;
}
QSlider::handle:horizontal {
  background: #ffffff;
  border: 2px solid __ACCENT__;
  width: 14px;
  height: 14px;
  margin: -5px 0;
  border-radius: 8px;
}
QSlider::handle:horizontal:hover {
  background: #eef3ff;
}
QSlider::groove:horizontal:disabled {
  background: #eef0f5;
}
QSlider::sub-page:horizontal:disabled {
  background: #cbd5e1;
}
QSlider::handle:horizontal:disabled {
  background: #f4f5f9;
  border-color: #cbd5e1;
}

QProgressBar {
  background: #f2f5fb;
  border: 1px solid #e5eaf5;
  border-radius: 10px;
  text-align: center;
  color: #151e23;
  font-weight: 700;
  font-size: 11px;
  min-height: 20px;
  max-height: 22px;
}
QProgressBar::chunk {
  background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 __ACCENT__, stop:1 __ACCENT_HOVER__);
  border-radius: 9px;
}

/* ---- Shell & Log text areas ---- */
QPlainTextEdit#shellOutput {
  background: #f8fafe;
  color: #151e23;
  border: 1px solid #e5eaf4;
  border-radius: 12px;
  padding: 8px;
  selection-background-color: #dbe6ff;
  selection-color: #151e23;
}
QPlainTextEdit#logOutput {
  background: #fbfcfe;
  color: #151e23;
  border: 1px solid #e5eaf4;
  border-radius: 12px;
  padding: 8px;
  selection-background-color: #dbe6ff;
  selection-color: #151e23;
}

/* ---- Safety & Alert boxes ---- */
QFrame#safetyBox {
  background: #fff9ed;
  border: 1px solid #fde6b8;
  border-radius: 12px;
}
QFrame#safetyBox[unlocked="true"] {
  background: #fff5f5;
  border: 1px solid #fecdd3;
}
QLabel#safetyWarning {
  color: #9a3412;
  font-size: 12px;
  font-weight: 600;
}
QLabel#motorBadge {
  border-radius: 9px;
  padding: 2px 10px;
  font-size: 11px;
  font-weight: 700;
}
QLabel#motorBadge[state="locked"] {
  background: #f4f5f9;
  color: #6b7280;
}
QLabel#motorBadge[state="unlocked"] {
  background: #fff8eb;
  color: #b45309;
}
QLabel#motorBadge[state="active"] {
  background: #fff1ee;
  color: #e51837;
}
QLabel#stdChip {
  color: #6b7280;
  background: #ffffff;
  border: 1px solid #eceff6;
  border-radius: 5px;
  padding: 1px 4px;
  font-size: 10px;
}
QLabel#paramPill {
  color: #4d4d4d;
  background: #ffffff;
  border: 1px solid #eceff6;
  border-radius: 7px;
  padding: 3px 8px;
  font-size: 11px;
}

/* ---- Scrollbars & Splitters ---- */
QSplitter::handle {
  background: transparent;
}
QSplitter::handle:hover {
  background: rgba(27, 89, 248, 50);
  border-radius: 2px;
}
QScrollBar:vertical {
  background: transparent;
  width: 8px;
  margin: 2px;
}
QScrollBar::handle:vertical {
  background: #d5dce8;
  border-radius: 4px;
  min-height: 24px;
}
QScrollBar::handle:vertical:hover {
  background: #94a3b8;
}
QScrollBar:horizontal {
  background: transparent;
  height: 8px;
  margin: 2px;
}
QScrollBar::handle:horizontal {
  background: #d5dce8;
  border-radius: 4px;
  min-width: 24px;
}
QScrollBar::handle:horizontal:hover {
  background: #94a3b8;
}
QScrollBar::add-line, QScrollBar::sub-line {
  width: 0px;
  height: 0px;
}
QScrollBar::add-page, QScrollBar::sub-page {
  background: transparent;
}
)QSS";
}  // namespace

const QVector<AppTheme::PresetInfo>& AppTheme::presets()
{
  static const QVector<PresetInfo> kPresets = {
    { BackgroundPreset::MintSage, "mint_sage", "Mint Tech (科技薄荷绿 · 默认)",
      "qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #cfece0, stop:1 #b5dfd0)", "#c3e6d8",
      "qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #d8f1e7, stop:1 #c4e6d9)", "#0b2e23",
      "#eef9f4", "#0c2b21", "#4b7466", "#255244", "#dff2ea", "#e2f5ec",
      "#10b981", "#a3d3c0", "#a9d6c4", "#eef8f4",
      "#0b875b", "#086a47", "#daf4e9", "#a7e3cb", false },

    { BackgroundPreset::CyberBlue, "cyber_blue", "Cyber Blue (赛博科技蓝)",
      "qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #cadcf8, stop:1 #b0cbf5)", "#bdd4f6",
      "qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #d5e4fb, stop:1 #bfd6f8)", "#0e2246",
      "#eff5ff", "#0f2347", "#536e96", "#2a4570", "#dfebff", "#e2edff",
      "#2563eb", "#a7c3ee", "#adc7ee", "#eef4ff",
      "#1b59f8", "#1342be", "#e0ebff", "#b8d0ff", false },

    { BackgroundPreset::CarbonObsidian, "carbon_obsidian", "Carbon Obsidian (暗夜曜石科技)",
      "qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #1e293b, stop:1 #0f172a)", "#172033",
      "qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #1e293b, stop:1 #162033)", "#f1f5f9",
      "#162032", "#f1f5f9", "#94a3b8", "#cbd5e1", "#243249", "#1e2c42",
      "#1e293b", "#334155", "#475569", "#f2f6fc",
      "#0284c7", "#0369a1", "#e0f2fe", "#7dd3fc", true },

    { BackgroundPreset::QuantumViolet, "quantum_violet", "Quantum Violet (量子星云紫)",
      "qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #d7cef7, stop:1 #c1b3f2)", "#ccc0f5",
      "qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #dfd8fa, stop:1 #cec2f6)", "#211542",
      "#f5f2ff", "#221642", "#6c5d94", "#3d2e6b", "#e9e3fc", "#ece6fd",
      "#7c3aed", "#b9aae8", "#bfb2ea", "#f4f1fd",
      "#6d28d9", "#541db0", "#ede9fe", "#c4b5fd", false },

    { BackgroundPreset::DeepTeal, "deep_teal", "Deep Teal (深海激光青)",
      "qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #143c44, stop:1 #0a242b)", "#0f3038",
      "qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #153f47, stop:1 #0e2e36)", "#ecfeff",
      "#0e2e36", "#ecfeff", "#8ec5cc", "#c7ebef", "#184650", "#143b44",
      "#0d9488", "#235761", "#2c6670", "#eff9fa",
      "#0d9488", "#0f766e", "#ccfbf1", "#5eead4", true },

    { BackgroundPreset::TitaniumGray, "titanium_gray", "Titanium Gray (钛金工业灰)",
      "qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #d1d8e2, stop:1 #bcc6d4)", "#c6cfdc",
      "qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #dae0e8, stop:1 #c8d1dd)", "#151e23",
      "#f1f4f8", "#151e23", "#5c6778", "#334155", "#e2e7ef", "#e6ebf2",
      "#64748b", "#aeb9c9", "#b5c0cf", "#f3f6fa",
      "#2563eb", "#1d4ed8", "#dbeafe", "#93c5fd", false },

    { BackgroundPreset::ChampagneGold, "champagne_gold", "Champagne Gold (土豪金)",
      "qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #f3e4bc, stop:1 #e5cc90)", "#ecd8a6",
      "qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #f7ebd0, stop:1 #ebd7a5)", "#3b2806",
      "#fdf9ee", "#3b2806", "#8c6d2e", "#5e4512", "#f6ebd0", "#f8eed6",
      "#d4a017", "#dac187", "#dfc892", "#fcf8ee",
      "#b8860b", "#966b07", "#f8ebd0", "#e6cb8c", false },
  };
  return kPresets;
}

const AppTheme::PresetInfo& AppTheme::presetInfo(BackgroundPreset preset)
{
  const auto& list = presets();
  for (const PresetInfo& info : list)
  {
    if (info.preset == preset)
    {
      return info;
    }
  }
  return list.first();
}

AppTheme::BackgroundPreset AppTheme::presetFromId(const QString& id)
{
  for (const PresetInfo& info : presets())
  {
    if (id == QLatin1String(info.id))
    {
      return info.preset;
    }
  }
  return BackgroundPreset::MintSage;
}

QString AppTheme::presetId(BackgroundPreset preset)
{
  return QString::fromLatin1(presetInfo(preset).id);
}

QPalette AppTheme::lightPalette(BackgroundPreset preset)
{
  const PresetInfo& info = presetInfo(preset);
  QPalette p;
  p.setColor(QPalette::Window, QColor(info.windowColorHex));
  p.setColor(QPalette::WindowText, QColor("#151e23"));
  p.setColor(QPalette::Base, QColor("#ffffff"));
  p.setColor(QPalette::AlternateBase, QColor(info.subCardHex));
  p.setColor(QPalette::Text, QColor("#151e23"));
  p.setColor(QPalette::Button, QColor("#ffffff"));
  p.setColor(QPalette::ButtonText, QColor("#151e23"));
  p.setColor(QPalette::Highlight, QColor(info.accentHex));
  p.setColor(QPalette::HighlightedText, Qt::white);
  p.setColor(QPalette::Link, QColor(info.accentHex));
#if QT_VERSION >= QT_VERSION_CHECK(5, 12, 0)
  p.setColor(QPalette::PlaceholderText, QColor("#9ca3af"));
#endif
  p.setColor(QPalette::Disabled, QPalette::WindowText, QColor("#9ca3af"));
  p.setColor(QPalette::Disabled, QPalette::Text, QColor("#9ca3af"));
  p.setColor(QPalette::Disabled, QPalette::ButtonText, QColor("#9ca3af"));
  return p;
}

QString AppTheme::styleSheet(BackgroundPreset preset)
{
  const PresetInfo& info = presetInfo(preset);
  QString qss = QString::fromUtf8(kLightThemeQss);
  qss.replace(QStringLiteral("__CANVAS__"), QLatin1String(info.canvasBg));
  qss.replace(QStringLiteral("__HEADER_BG__"), QLatin1String(info.headerBg));
  qss.replace(QStringLiteral("__HEADER_TEXT__"), QLatin1String(info.headerTextHex));
  qss.replace(QStringLiteral("__SIDEBAR_BG__"), QLatin1String(info.sidebarBg));
  qss.replace(QStringLiteral("__SIDEBAR_TEXT__"), QLatin1String(info.sidebarTextHex));
  qss.replace(QStringLiteral("__SIDEBAR_MUTED__"), QLatin1String(info.sidebarMutedHex));
  qss.replace(QStringLiteral("__SIDEBAR_NAV_TEXT__"), QLatin1String(info.sidebarNavTextHex));
  qss.replace(QStringLiteral("__SIDEBAR_HOVER__"), QLatin1String(info.sidebarHoverBg));
  qss.replace(QStringLiteral("__SIDEBAR_STATUS_BG__"), QLatin1String(info.sidebarStatusBg));
  qss.replace(QStringLiteral("__DIVIDER__"), QLatin1String(info.dividerHex));
  qss.replace(QStringLiteral("__SUBCARD__"), QLatin1String(info.subCardHex));
  qss.replace(QStringLiteral("__ACCENT__"), QLatin1String(info.accentHex));
  qss.replace(QStringLiteral("__ACCENT_HOVER__"), QLatin1String(info.accentHoverHex));
  qss.replace(QStringLiteral("__ACCENT_SOFT__"), QLatin1String(info.accentSoftBg));
  qss.replace(QStringLiteral("__ACCENT_SOFT_BORDER__"), QLatin1String(info.accentSoftBorder));
  return qss;
}

void AppTheme::apply(QWidget* root, BackgroundPreset preset)
{
  g_activePreset = preset;
  root->setObjectName("athenaRoot");
  root->setAutoFillBackground(true);
  root->setPalette(lightPalette(preset));
  root->setStyleSheet(styleSheet(preset));
  root->update();
}

void AppTheme::repolish(QWidget* widget)
{
  if (!widget || !widget->style())
  {
    return;
  }
  widget->style()->unpolish(widget);
  widget->style()->polish(widget);
  widget->update();
}

namespace
{
// Lightweight elevated card container painted directly with QPainter.
// Avoids QGraphicsDropShadowEffect completely: QGraphicsEffect inside
// ScreenScaling's QGraphicsProxyWidget causes heavy CPU blur overhead and
// partial/missing widget repaints on Windows.
class ShadowCardFrame : public QFrame
{
public:
  static constexpr int kPadLeft = 4;
  static constexpr int kPadTop = 3;
  static constexpr int kPadRight = 4;
  static constexpr int kPadBottom = 7;

  explicit ShadowCardFrame(QWidget* parent = nullptr) : QFrame(parent)
  {
    setObjectName("card");
    setAttribute(Qt::WA_StyledBackground, false);
  }

protected:
  void paintEvent(QPaintEvent*) override
  {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    const QRectF cardRect =
        QRectF(rect()).adjusted(kPadLeft + 0.5, kPadTop + 0.5, -(kPadRight + 0.5), -(kPadBottom + 0.5));
    constexpr qreal kRadius = 15.0;

    // 4-layer soft elevation shadow (bottom-weighted, crisp edge separation).
    struct ShadowLayer
    {
      qreal spread;
      qreal dy;
      int alpha;
    };
    static constexpr ShadowLayer kLayers[] = {
      { 3.5, 4.0, 4 },
      { 2.2, 2.8, 8 },
      { 1.1, 1.8, 12 },
      { 0.3, 0.8, 16 },
    };

    p.setPen(Qt::NoPen);
    for (const ShadowLayer& layer : kLayers)
    {
      QRectF sr = cardRect.adjusted(-layer.spread, -layer.spread * 0.4 + layer.dy, layer.spread,
                                    layer.spread * 0.7 + layer.dy);
      p.setBrush(QColor(15, 23, 42, layer.alpha));
      p.drawRoundedRect(sr, kRadius + layer.spread * 0.5, kRadius + layer.spread * 0.5);
    }

    // Crisp white card surface + subtle theme-harmonized hairline border.
    const AppTheme::PresetInfo& info = AppTheme::presetInfo(g_activePreset);
    p.setBrush(QColor(255, 255, 255));
    p.setPen(QPen(QColor(info.cardBorderHex), 1.0));
    p.drawRoundedRect(cardRect, kRadius, kRadius);
  }
};
}  // namespace

QFrame* AppTheme::createCardFrame(QWidget* parent)
{
  return new ShadowCardFrame(parent);
}

QFrame* AppTheme::makeCard(const QString& title, QWidget* content, QWidget* parent, QWidget* titleBadge,
                           QWidget* headerRight, bool showHeaderDivider)
{
  auto* frame = createCardFrame(parent);

  auto* layout = new QVBoxLayout(frame);
  layout->setContentsMargins(16 + ShadowCardFrame::kPadLeft, 12 + ShadowCardFrame::kPadTop,
                             16 + ShadowCardFrame::kPadRight, 14 + ShadowCardFrame::kPadBottom);
  layout->setSpacing(10);

  auto* head = new QHBoxLayout;
  head->setContentsMargins(0, 0, 0, 0);
  head->setSpacing(8);

  auto* titleLabel = new QLabel(title, frame);
  titleLabel->setObjectName("cardTitle");
  head->addWidget(titleLabel);

  if (titleBadge)
  {
    titleBadge->setParent(frame);
    head->addWidget(titleBadge);
  }
  head->addStretch();
  if (headerRight)
  {
    headerRight->setParent(frame);
    head->addWidget(headerRight);
  }
  layout->addLayout(head);

  if (showHeaderDivider)
  {
    auto* div = new QFrame(frame);
    div->setObjectName("cardHeaderDivider");
    div->setFixedHeight(1);
    layout->addWidget(div);
  }

  content->setParent(frame);
  layout->addWidget(content, /*stretch=*/1);
  return frame;
}

QString AppTheme::connectionPillStyle(bool connected, const QString& colorHint)
{
  if (colorHint == "#c92b2b")
  {
    return QStringLiteral(
        "background: #fff1ee; color: #e51837; border-radius: 10px; padding: 3px 10px; "
        "font-size: 11px; font-weight: 600;");
  }
  if (colorHint == "#e6c200")
  {
    return QStringLiteral(
        "background: #fff8eb; color: #b45309; border-radius: 10px; padding: 3px 10px; "
        "font-size: 11px; font-weight: 600;");
  }
  if (connected || colorHint == "#2eb82e")
  {
    return QStringLiteral(
        "background: #eafbf3; color: #12a165; border-radius: 10px; padding: 3px 10px; "
        "font-size: 11px; font-weight: 600;");
  }
  return QStringLiteral(
      "background: #f3f4f6; color: #6b7280; border-radius: 10px; padding: 3px 10px; "
      "font-size: 11px; font-weight: 600;");
}
