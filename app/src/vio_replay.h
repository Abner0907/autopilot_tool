#pragma once

#include "log_source.h"
#include <QObject>
#include <QJsonObject>
#include <memory>

// One asynchronous Octopus backend run. Owns its input snapshot and publishes
// a comparison only after a clean process exit and a complete summary.
class VioReplay : public QObject
{
  Q_OBJECT
public:
  explicit VioReplay(QObject* parent = nullptr);
  ~VioReplay() override;
  void start(const QString& engine, const QString& recording, const LogSource::Timeseries& odom);
  void cancel();
  QJsonObject summary() const;
  LogSource::Timeseries takeComparison();

signals:
  void progress(int percent, int frames);
  void finished(const QString& error, int frames, int matched);

private:
  struct State;
  std::unique_ptr<State> s;
  void pump();
  void readOutput();
  void finish(const QString& error);
};
