#include "status_text_panel.h"

#include "screen_scaling.h"

#include <QDateTime>
#include <QPlainTextEdit>
#include <QVBoxLayout>

StatusTextPanel::StatusTextPanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent)
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);

  _log = new QPlainTextEdit(this);
  _log->setReadOnly(true);
  _log->setMaximumBlockCount(1000);
  _log->setPlaceholderText("STATUSTEXT messages will appear here...");
  _log->setMinimumHeight(ScreenScaling::scaled(150));
  layout->addWidget(_log);

  connect(receiver, &MavlinkReceiver::statusTextReceived, this, &StatusTextPanel::onStatusTextReceived);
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
  // Matches UASMessageHandler::handleTextMessage's 3-way bucketing in
  // FlyDynamics3/QGC: Emergency/Alert/Critical/Error -> red,
  // Notice/Warning -> orange, everything else (Info/Debug) -> normal.
  switch (severity)
  {
    case MAV_SEVERITY_EMERGENCY:
    case MAV_SEVERITY_ALERT:
    case MAV_SEVERITY_CRITICAL:
    case MAV_SEVERITY_ERROR:
      return "#c92b2b";  // red
    case MAV_SEVERITY_NOTICE:
    case MAV_SEVERITY_WARNING:
      return "#e6a000";  // orange
    default:
      return "#a0a0a0";  // grey, for info/debug
  }
}

void StatusTextPanel::onStatusTextReceived(const QString& text, quint8 severity)
{
  const QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss");
  const QString line = QString("[%1] [%2] %3")
                            .arg(timestamp, severityLabel(severity), text.toHtmlEscaped());
  _log->appendHtml(QString("<span style=\"color:%1\">%2</span>").arg(severityColor(severity), line));
}
