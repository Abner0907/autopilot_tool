#pragma once

#include <QWidget>
#include <memory>
#include <vector>

#include "ulog_parser.h"

class QTableWidget;
class QLabel;
class QLineEdit;
class QPushButton;

// Standalone ULog (.ulg) file viewer - modeled on mavftp_gui.py's "ULog
// Viewer" window (open_ulog_viewer, its "Message Info"/"Logged Messages"
// tabs): pick a .ulg file (typically one just fetched via Log
// Download...) and browse its INFO key/value properties and LOGGING
// (STATUSTEXT-style) messages. Parsing is done by ulog_parser.h/.cpp, a
// trimmed port of PlotJuggler's DataLoadULog plugin's ulog_parser.
class ULogViewerWindow : public QWidget
{
  Q_OBJECT
public:
  explicit ULogViewerWindow(QWidget* parent = nullptr);

private slots:
  void onOpenFileClicked();
  void onLogSearchChanged(const QString& text);

private:
  void loadFile(const QString& path);
  void populateInfo();
  void populateLogs();
  void applyLogFilter(const QString& text);

  QPushButton* _openButton;
  QLabel* _fileLabel;

  QTableWidget* _infoTable;

  QLineEdit* _logSearch;
  QTableWidget* _logTable;

  std::unique_ptr<ULogParser> _parser;
  std::vector<char> _fileBytes;
};
