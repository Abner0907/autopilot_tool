#include "launcher.h"

#include <QCoreApplication>
#include <QCryptographicHash>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QProcess>
#include <QTimer>

namespace calibration
{
Launcher& Launcher::instance()
{
  static Launcher launcher;
  return launcher;
}

void Launcher::watchVersion(QLabel* badge, QWidget* window)
{
  // A scaled header can be inside a graphics proxy. Parent dialogs to the real window.
  if (_unlocked)
    return;
  _window = window;
  badge->installEventFilter(this);
  connect(this, &Launcher::unlocked, badge, [this, badge] { badge->removeEventFilter(this); });
  connect(badge, &QObject::destroyed, this, [this] { _clicks = 0; });
}

bool Launcher::eventFilter(QObject*, QEvent* event)
{
  if (_unlocked || _promptPending)
    return false;
  if (event->type() == QEvent::Leave || event->type() == QEvent::Hide)
    _clicks = 0;

  // Qt delivers the second press of a rapid pair as a double-click.
  if (event->type() != QEvent::MouseButtonPress && event->type() != QEvent::MouseButtonDblClick)
    return false;
  const auto* mouse = static_cast<QMouseEvent*>(event);
  if (mouse->button() != Qt::LeftButton)
  {
    _clicks = 0;
    return false;
  }
  if (_lastClick.isValid() && _lastClick.elapsed() > 1500)
    _clicks = 0;
  _lastClick.start();
  if (++_clicks == 10)
  {
    _clicks = 0;
    _promptPending = true;
    QTimer::singleShot(0, this, [this] {
      if (_window)
        askPassword(_window);
      _promptPending = false;
    });
  }
  event->accept();
  return true;
}

void Launcher::askPassword(QWidget* window)
{
  bool ok = false;
  const QString password = QInputDialog::getText(window, "VIO Calibration", "Password",
                                                 QLineEdit::Password, {}, &ok);
  if (!ok)
    return;
  const auto digest = QCryptographicHash::hash(password.toUtf8(), QCryptographicHash::Sha256).toHex();
  if (digest != "c775e7b757ede630cd0aa1113bd102661ab38829ca52a6422ab782862f268646")
  {
    QMessageBox::warning(window, "VIO Calibration", "Incorrect password.");
    return;
  }
  _unlocked = true;
  emit unlocked();
}

void Launcher::open(const QString& mcap) const
{
  if (!_unlocked)
    return;
  auto path = QCoreApplication::applicationDirPath() + "/AthenaCalibration";
#ifdef Q_OS_WIN
  path += ".exe";
#endif
  if (!QProcess::startDetached(path, mcap.isEmpty() ? QStringList{} : QStringList{mcap}))
    QMessageBox::warning(nullptr, "Calibration", "Cannot launch " + path);
}
}  // namespace calibration
