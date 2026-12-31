#pragma once
#include <QJsonObject>
#include <QThread>
#include <memory>
class McapParser;

namespace calibration
{
// Each worker owns an immutable snapshot of the form. No QWidget crosses threads.
class Job final : public QThread
{
  Q_OBJECT
public:
  Job(const QString& task, const QJsonObject& inputs, QObject* parent = nullptr);
  ~Job() override;
  std::unique_ptr<McapParser> recording;
  QJsonObject result;
  QString error;
  const QString task;
signals:
  void message(QString text);
  void phase(QString title);
  void progress(int percent);
  void detectionProgress(int images, int total);

private:
  void run() override;
  void execute();
  QJsonObject invoke(const QString& program, QStringList args, const QByteArray& input = {});
  QJsonObject worker(const QString& action, QJsonObject extra = {});
  void solve(bool joint);
  void check(const QString& chain);
  QString str(const QString& name) const;
  QStringList window(bool joint);
  QJsonObject q;
  QString calibrationStage;
  QString prefix;
  QStringList ids;
  double duration = 0;
  bool restricted = false;
};
} // namespace calibration
