#include <QApplication>
#include <QIcon>

#include "connect_dialog.h"
#include "mainwindow.h"
#include "screen_scaling.h"

int main(int argc, char* argv[])
{
  QApplication app(argc, argv);
  QApplication::setApplicationName("autopilot_tools");
  QApplication::setWindowIcon(QIcon(":/icon_codev.ico"));

  // Must happen before any widget is constructed: widgets cache metrics
  // from the application font when they are created. A no-op on a normal
  // desktop screen, and on a screen it can't measure.
  ScreenScaling::applyApplicationScaling(app);

  ConnectDialog dialog;
  if (dialog.exec() != QDialog::Accepted)
  {
    return 0;
  }

  MainWindow window(dialog.takeLink());
  // 900x700 is what the layout is designed around; on anything smaller
  // (Android, small laptops) this opens the window at the screen's size
  // instead, and the panels scale themselves down to match.
  ScreenScaling::applyPreferredSize(&window, 900, 700);
  window.show();

  return app.exec();
}
