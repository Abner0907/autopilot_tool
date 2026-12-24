#pragma once

#include "log_source.h"
#include <QWidget>
#include <array>
#include <map>

class QLabel;
class QProgressBar;

class VioHealthPanel : public QWidget
{
public:
  explicit VioHealthPanel(QWidget* parent);
  void setLog(const LogSource* log, quint64 origin);
  void setTime(double seconds);

private:
  // Borrow the parser's sorted samples. No resampling or merging clocks.
  struct Stream
  {
    const LogSource::Timeseries* series = nullptr;
    std::map<std::string, const std::vector<double>*> fields;
    size_t row = 0;
    bool fresh = false;
    qint64 age = -1;
    void seek(quint64 target, qint64 maxAge);
    double get(const std::string& name) const;
    QString status() const;
  };
  quint64 _origin = 0;
  Stream _odom, _stats;
  std::array<Stream, 2> _pairs;
  QProgressBar* _score;
  QLabel* _flags;
  std::map<QString, QLabel*> _labels;
};
