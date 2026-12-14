#pragma once

#include <QVector>
#include <QWidget>

#include "mavlink_receiver.h"

class QLabel;
class QPlainTextEdit;
class QPushButton;

// Prints every reassembled STATUSTEXT message (see
// MavlinkReceiver::handleStatusText), color-coded by MAV_SEVERITY, in a
// scrolling log at the bottom of the window with ALL / CRITICAL / INFO
// filtering and a live critical counter badge.
class StatusTextPanel : public QWidget
{
  Q_OBJECT
public:
  explicit StatusTextPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

  void clear();
  int criticalCount() const { return _criticalCount; }

  // Widgets designed to sit in the parent card's header bar.
  QLabel* statusBadge() const { return _statusBadge; }
  QWidget* headerControls() const { return _headerControls; }

signals:
  void criticalCountChanged(int count);

private slots:
  void onStatusTextReceived(const QString& text, quint8 severity);

private:
  enum class Filter
  {
    All,
    Critical,
    Info,
  };

  struct LogEntry
  {
    QString timestamp;
    QString text;
    quint8 severity = MAV_SEVERITY_INFO;
  };

  static QString severityLabel(quint8 severity);
  static QString severityColor(quint8 severity);
  static bool isCriticalOrWarning(quint8 severity);

  bool matchesFilter(quint8 severity) const;
  void setFilter(Filter filter);
  void appendEntryHtml(const LogEntry& entry);
  void rebuildView();
  void updateStatusBadge();

  QPlainTextEdit* _log;
  QLabel* _statusBadge = nullptr;
  QWidget* _headerControls = nullptr;
  QPushButton* _allBtn = nullptr;
  QPushButton* _critBtn = nullptr;
  QPushButton* _infoBtn = nullptr;

  Filter _filter = Filter::All;
  QVector<LogEntry> _entries;
  int _criticalCount = 0;
};
