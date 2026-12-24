#pragma once

#include <QWidget>

class QComboBox;
class QTableWidget;
class QTableView;
class QMenu;
class QLabel;
class QPushButton;
class TimingChart;
class TimingEvents;
namespace continuity { class Report; }

class ContinuityPanel : public QWidget
{
public:
  explicit ContinuityPanel(QWidget* parent, QMenu* exports = nullptr);
  void setReport(const continuity::Report* report, const QString& path);

private:
  void selectStream();
  void focusEvent(int index);
  void fullRange();
  void save(bool png);

  const continuity::Report* _report = nullptr;
  QString _path;
  QComboBox* _stream;
  QTableWidget* _summary;
  QTableView* _events;
  TimingEvents* _model;
  TimingChart* _chart;
  QLabel* _status;
  QPushButton* _longest;
  QPushButton* _full;
  QPushButton* _csv;
  QPushButton* _png;
};
