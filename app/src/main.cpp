#include <QApplication>
#include <QIcon>

#include "connect_dialog.h"
#include "mainwindow.h"
#include "screen_scaling.h"

int main(int argc, char* argv[])
{
  QApplication app(argc, argv);
  QApplication::setApplicationName("autopilot_tools");
  QApplication::setWindowIcon(QIcon(":/icon_octorpus.ico"));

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
  // The panels outgrew any fixed window size - opened at one, the right
  // and bottom of the layout were simply cut off. So the window is sized to
  // what its content needs (within the screen), and the content is scaled
  // to whatever the window actually is, now and whenever it is resized:
  // everything stays visible, in the same arrangement, just smaller when
  // the window is.
  ScreenScaling::fitContentToWindow(&window, 900, 700);
  window.show();

  return app.exec();
}
