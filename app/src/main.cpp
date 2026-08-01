#include <QApplication>

#include "connect_dialog.h"
#include "mainwindow.h"

int main(int argc, char* argv[])
{
  QApplication app(argc, argv);
  QApplication::setApplicationName("autopilot_tools");

  ConnectDialog dialog;
  if (dialog.exec() != QDialog::Accepted)
  {
    return 0;
  }

  MainWindow window(dialog.takeLink());
  window.resize(420, 220);
  window.show();

  return app.exec();
}
