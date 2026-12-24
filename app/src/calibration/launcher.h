#pragma once

#include <QElapsedTimer>
#include <QObject>
#include <QPointer>

class QLabel;
class QWidget;

namespace calibration
{
// Session-only visibility for the Athena UI. The standalone solver has its own entry point.
class Launcher final : public QObject
{
  Q_OBJECT
public:
  static Launcher& instance();
  void watchVersion(QLabel* badge, QWidget* window);
  bool isUnlocked() const { return _unlocked; }
  void open(const QString& mcap = {}) const;

signals:
  void unlocked();

private:
  Launcher() = default;
  void askPassword(QWidget* window);
  bool eventFilter(QObject* watched, QEvent* event) override;

  QPointer<QWidget> _window;
  QElapsedTimer _lastClick;
  int _clicks = 0;
  bool _unlocked = false;
  bool _promptPending = false;
};
}  // namespace calibration
