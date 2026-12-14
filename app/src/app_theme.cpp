#include "app_theme.h"

#include <QColor>
#include <QFrame>
#include <QGraphicsDropShadowEffect>
#include <QHBoxLayout>
#include <QLabel>
#include <QPalette>
#include <QStyle>
#include <QVBoxLayout>
#include <QWidget>

namespace
{
const char* const kLightThemeQss = R"QSS(
QWidget#athenaRoot {
  background: rgba(241, 241, 241, 255);
  color: #151e23;
}

QLabel {
  color: #151e23;
  font-size: 12px;
  background: transparent;
}
QLabel#pageTitle {
  color: #000000;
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
  color: #1b59f8;
  background: #f2f7ff;
  border-radius: 9px;
  padding: 2px 9px;
  font-size: 11px;
  font-weight: 600;
}
QLabel#subtleBadge {
  color: #6b7280;
  background: #f4f5f9;
  border-radius: 9px;
  padding: 2px 9px;
  font-size: 11px;
  font-weight: 600;
}

/* ---- Left persistent sidebar (BenchSidebar) ---- */
QFrame#benchSidebar {
  background: #ffffff;
  border-right: 1px solid #c9ced8;
}
QLabel#sidebarBrand {
  color: #151e23;
  font-size: 15px;
  font-weight: 700;
}
QLabel#sidebarSub {
  color: #7b8494;
  font-size: 11px;
  font-weight: 500;
}
QLabel#sidebarGroup {
  color: #8b95a5;
  font-size: 10px;
  font-weight: 700;
  padding-left: 10px;
}
QPushButton#sidebarToggle {
  background: #f5f6fa;
  border: 1px solid #eff0f6;
  border-radius: 8px;
  padding: 4px;
}
QPushButton#sidebarToggle:hover {
  background: #eef2ff;
  border-color: #d6e4ff;
}
QPushButton#navItem {
  background: transparent;
  border: none;
  border-radius: 11px;
  color: #4b5563;
  font-size: 13px;
  font-weight: 600;
  padding: 9px 12px;
  text-align: left;
}
QPushButton#navItem:hover {
  background: #f5f6fa;
  color: #000000;
}
QPushButton#navItem[active="true"] {
  background: rgba(27, 89, 248, 25);
  color: #1b59f8;
}
QFrame#sidebarStatusCard {
  background: #f9fafe;
  border: 1px solid #cfd5e2;
  border-radius: 14px;
}

/* ---- Top header bar ---- */
QFrame#topHeader {
  background: rgba(241, 241, 241, 255);
  border-bottom: 1px solid #c9ced8;
}

/* ---- White rounded cards ---- */
QFrame#card {
  background: #ffffff;
  border: 1px solid #e2e6ef;
  border-radius: 16px;
}
QFrame#cardHeaderDivider {
  background: #ebeff6;
  border: none;
}
QFrame#subCard {
  background: #f9fafe;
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
  color: #1b59f8;
  font-size: 15px;
  font-weight: 700;
}
QLabel#uuidValue {
  color: #1b59f8;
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
  background: #1b59f8;
  border: 1px solid #1b59f8;
  color: #ffffff;
}
QPushButton#primary:hover {
  background: #1447cc;
  border-color: #1447cc;
  color: #ffffff;
}
QPushButton#primary:pressed {
  background: #103bb0;
}
QPushButton#primary:disabled {
  background: #dbe6ff;
  border-color: #dbe6ff;
  color: #8aa7f7;
}

QPushButton#softPrimary {
  background: #eef3ff;
  border: 1px solid #d6e4ff;
  color: #1b59f8;
}
QPushButton#softPrimary:hover {
  background: #1b59f8;
  border-color: #1b59f8;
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
  background: #1b59f8;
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
  background: #1b59f8;
  border-color: #1b59f8;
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
  background: #1b59f8;
  border-radius: 3px;
}
QSlider::handle:horizontal {
  background: #ffffff;
  border: 2px solid #1b59f8;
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
  background: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #4c82fb, stop:1 #1b59f8);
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

QPalette AppTheme::lightPalette()
{
  QPalette p;
  p.setColor(QPalette::Window, QColor(241, 241, 241));
  p.setColor(QPalette::WindowText, QColor("#151e23"));
  p.setColor(QPalette::Base, QColor("#ffffff"));
  p.setColor(QPalette::AlternateBase, QColor("#f9fafe"));
  p.setColor(QPalette::Text, QColor("#151e23"));
  p.setColor(QPalette::Button, QColor("#ffffff"));
  p.setColor(QPalette::ButtonText, QColor("#151e23"));
  p.setColor(QPalette::Highlight, QColor("#1b59f8"));
  p.setColor(QPalette::HighlightedText, Qt::white);
  p.setColor(QPalette::Link, QColor("#1b59f8"));
#if QT_VERSION >= QT_VERSION_CHECK(5, 12, 0)
  p.setColor(QPalette::PlaceholderText, QColor("#9ca3af"));
#endif
  p.setColor(QPalette::Disabled, QPalette::WindowText, QColor("#9ca3af"));
  p.setColor(QPalette::Disabled, QPalette::Text, QColor("#9ca3af"));
  p.setColor(QPalette::Disabled, QPalette::ButtonText, QColor("#9ca3af"));
  return p;
}

QString AppTheme::styleSheet()
{
  return QString::fromUtf8(kLightThemeQss);
}

void AppTheme::apply(QWidget* root)
{
  root->setObjectName("athenaRoot");
  root->setAutoFillBackground(true);
  root->setPalette(lightPalette());
  root->setStyleSheet(styleSheet());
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

void AppTheme::applyCardShadow(QWidget* card)
{
  if (!card)
  {
    return;
  }
  auto* shadow = new QGraphicsDropShadowEffect(card);
  shadow->setBlurRadius(20);
  shadow->setOffset(0, 4);
  shadow->setColor(QColor(15, 23, 42, 48));
  card->setGraphicsEffect(shadow);
}

QFrame* AppTheme::makeCard(const QString& title, QWidget* content, QWidget* parent, QWidget* titleBadge,
                           QWidget* headerRight, bool showHeaderDivider)
{
  auto* frame = new QFrame(parent);
  frame->setObjectName("card");
  applyCardShadow(frame);

  auto* layout = new QVBoxLayout(frame);
  layout->setContentsMargins(16, 12, 16, 14);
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
