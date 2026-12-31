#include "calibration_feature.h"
#if ATHENA_ENABLE_VIO_CALIBRATION
#include "calibration/launcher.h"
#endif
#include <QApplication>
#include <QIcon>
#include <QTimer>
#include "ulog_viewer_window.h"

#include "connect_dialog.h"
#include "mainwindow.h"
#include "screen_scaling.h"

int main(int argc, char* argv[])
{
  QApplication app(argc, argv);
  QApplication::setApplicationName("Athena");
  QApplication::setDesktopFileName("Athena");
  QApplication::setWindowIcon(QIcon(":/icon_auto.png"));

  // Must happen before any widget is constructed: widgets cache metrics
  // from the application font when they are created. A no-op on a normal
  // desktop screen, and on a screen it can't measure.
  ScreenScaling::applyApplicationScaling(app);

  const auto args = app.arguments();
#if ATHENA_ENABLE_VIO_CALIBRATION
  if (args.value(1) == "--calibrate")
  {
    // Keep offline startup, but require the same gesture as the sidebar.
    MainWindow window(nullptr);
    auto& launcher = calibration::Launcher::instance();
    QObject::connect(&launcher, &calibration::Launcher::unlocked, &window,
                     [path = args.value(2)] { calibration::Launcher::instance().open(path); });
    ScreenScaling::fitContentToWindow(&window, 900, 700);
    window.show();
    return app.exec();
  }
#endif
  if ((args.size() == 2 && args[1].endsWith(".mcap", Qt::CaseInsensitive)) ||
      (args.size() == 3 && args[1] == "--plot"))
  {
    ULogViewerWindow viewer;
    viewer.show();
    QTimer::singleShot(0, &viewer, [&viewer, args] { viewer.loadFile(args.last(), false); });
    return app.exec();
  }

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
