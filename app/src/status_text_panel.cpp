#include "status_text_panel.h"

#include "screen_scaling.h"

#include <QDateTime>
#include <QFont>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QStyle>
#include <QVBoxLayout>

namespace
{
constexpr int kMaxEntries = 1000;
}  // namespace

StatusTextPanel::StatusTextPanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent)
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);

  _log = new QPlainTextEdit(this);
  _log->setObjectName("logOutput");
  _log->setReadOnly(true);
  _log->setMaximumBlockCount(kMaxEntries);
  _log->setPlaceholderText("STATUSTEXT messages will appear here...");
  _log->setMinimumHeight(ScreenScaling::scaled(110));
  QFont mono("monospace");
  mono.setStyleHint(QFont::TypeWriter);
  mono.setPixelSize(11);
  _log->setFont(mono);
  layout->addWidget(_log);

  _statusBadge = new QLabel("0 CRITICAL");
  updateStatusBadge();

  _headerControls = new QWidget;
  auto* ctrlLayout = new QHBoxLayout(_headerControls);
  ctrlLayout->setContentsMargins(0, 0, 0, 0);
  ctrlLayout->setSpacing(5);

  const auto makeFilterBtn = [this, ctrlLayout](const QString& label, Filter f) {
    auto* btn = new QPushButton(label, _headerControls);
    btn->setObjectName("filterTab");
    btn->setCursor(Qt::PointingHandCursor);
    connect(btn, &QPushButton::clicked, this, [this, f]() { setFilter(f); });
    ctrlLayout->addWidget(btn);
    return btn;
  };
  _allBtn = makeFilterBtn("ALL", Filter::All);
  _critBtn = makeFilterBtn("CRITICAL", Filter::Critical);
  _infoBtn = makeFilterBtn("INFO", Filter::Info);

  auto* clearBtn = new QPushButton("Clear", _headerControls);
  clearBtn->setObjectName("dangerOutline");
  clearBtn->setCursor(Qt::PointingHandCursor);
  clearBtn->setStyleSheet("padding: 3px 10px; font-size: 11px;");
  connect(clearBtn, &QPushButton::clicked, this, &StatusTextPanel::clear);
  ctrlLayout->addWidget(clearBtn);

  setFilter(Filter::All);

  connect(receiver, &MavlinkReceiver::statusTextReceived, this, &StatusTextPanel::onStatusTextReceived);
}

void StatusTextPanel::clear()
{
  _entries.clear();
  _log->clear();
  if (_criticalCount != 0)
  {
    _criticalCount = 0;
    updateStatusBadge();
    emit criticalCountChanged(0);
  }
}

QString StatusTextPanel::severityLabel(quint8 severity)
{
  switch (severity)
  {
    case MAV_SEVERITY_EMERGENCY:
      return "EMERGENCY";
    case MAV_SEVERITY_ALERT:
      return "ALERT";
    case MAV_SEVERITY_CRITICAL:
      return "CRITICAL";
    case MAV_SEVERITY_ERROR:
      return "ERROR";
    case MAV_SEVERITY_WARNING:
      return "WARNING";
    case MAV_SEVERITY_NOTICE:
      return "NOTICE";
    case MAV_SEVERITY_INFO:
      return "INFO";
    case MAV_SEVERITY_DEBUG:
      return "DEBUG";
    default:
      return "UNKNOWN";
  }
}

QString StatusTextPanel::severityColor(quint8 severity)
{
  switch (severity)
  {
    case MAV_SEVERITY_EMERGENCY:
    case MAV_SEVERITY_ALERT:
    case MAV_SEVERITY_CRITICAL:
    case MAV_SEVERITY_ERROR:
      return "#c81e37";  // crisp crimson on light background
    case MAV_SEVERITY_NOTICE:
    case MAV_SEVERITY_WARNING:
      return "#b45309";  // warm amber on light background
    default:
      return "#374151";  // dark slate for info/debug
  }
}

bool StatusTextPanel::isCriticalOrWarning(quint8 severity)
{
  return severity <= MAV_SEVERITY_WARNING;
}

bool StatusTextPanel::matchesFilter(quint8 severity) const
{
  switch (_filter)
  {
    case Filter::All:
      return true;
    case Filter::Critical:
      return isCriticalOrWarning(severity);
    case Filter::Info:
      return !isCriticalOrWarning(severity);
  }
  return true;
}

void StatusTextPanel::setFilter(Filter filter)
{
  _filter = filter;
  const auto syncBtn = [](QPushButton* btn, bool active) {
    if (!btn)
    {
      return;
    }
    btn->setProperty("active", active);
    btn->style()->unpolish(btn);
    btn->style()->polish(btn);
  };
  syncBtn(_allBtn, _filter == Filter::All);
  syncBtn(_critBtn, _filter == Filter::Critical);
  syncBtn(_infoBtn, _filter == Filter::Info);
  rebuildView();
}

void StatusTextPanel::appendEntryHtml(const LogEntry& entry)
{
  const QString line = QString("[%1] [%2] %3")
                           .arg(entry.timestamp, severityLabel(entry.severity), entry.text.toHtmlEscaped());
  _log->appendHtml(QString("<span style=\"color:%1\">%2</span>").arg(severityColor(entry.severity), line));
}

void StatusTextPanel::rebuildView()
{
  _log->clear();
  for (const LogEntry& entry : _entries)
  {
    if (matchesFilter(entry.severity))
    {
      appendEntryHtml(entry);
    }
  }
}

void StatusTextPanel::updateStatusBadge()
{
  if (!_statusBadge)
  {
    return;
  }
  if (_criticalCount > 0)
  {
    _statusBadge->setText(QString("%1 CRITICAL").arg(_criticalCount));
    _statusBadge->setStyleSheet(
        "background: #fff1ee; color: #e51837; border-radius: 9px; padding: 2px 9px; "
        "font-size: 11px; font-weight: 700;");
  }
  else
  {
    _statusBadge->setText("PREFLIGHT OK");
    _statusBadge->setStyleSheet(
        "background: #eafbf3; color: #12a165; border-radius: 9px; padding: 2px 9px; "
        "font-size: 11px; font-weight: 700;");
  }
}

void StatusTextPanel::onStatusTextReceived(const QString& text, quint8 severity)
{
  LogEntry entry;
  entry.timestamp = QDateTime::currentDateTime().toString("hh:mm:ss");
  entry.text = text;
  entry.severity = severity;

  if (_entries.size() >= kMaxEntries)
  {
    if (_entries.first().severity <= MAV_SEVERITY_ERROR && _criticalCount > 0)
    {
      --_criticalCount;
    }
    _entries.removeFirst();
  }
  _entries.append(entry);

  if (severity <= MAV_SEVERITY_ERROR)
  {
    ++_criticalCount;
    updateStatusBadge();
    emit criticalCountChanged(_criticalCount);
  }

  if (matchesFilter(severity))
  {
    appendEntryHtml(entry);
  }
}
