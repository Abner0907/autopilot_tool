#include <QApplication>
#include <QIcon>

#include "connect_dialog.h"
#include "mainwindow.h"

int main(int argc, char* argv[])
{
  QApplication app(argc, argv);
  QApplication::setApplicationName("autopilot_tools");
  QApplication::setWindowIcon(QIcon(":/icon_codev.ico"));

  ConnectDialog dialog;
  if (dialog.exec() != QDialog::Accepted)
  {
    return 0;
  }

  MainWindow window(dialog.takeLink());
#ifdef Q_OS_ANDROID
  window.showMaximized();
#else
  window.resize(900, 700);
  window.show();
#endif

  return app.exec();
}
