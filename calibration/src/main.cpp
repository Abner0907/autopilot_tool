#include "calibration/window.h"
#include "native.h"
#include <QApplication>
#include <QIcon>
#include <QMessageBox>
#ifdef _OPENMP
#include <omp.h>
#endif
int main(int argc, char** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--worker")
  {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QGuiApplication app(argc, argv);
    cv::setNumThreads(1);
#ifdef _OPENMP
    omp_set_num_threads(std::min(8, omp_get_max_threads()));
#endif
    try
    {
      auto q = native::J::parse(std::cin);
      auto reply = native::dispatch(q);
      std::cout << "\n@athena " << reply.dump() << std::endl;
      return 0;
    }
    catch (std::exception& e)
    {
      std::cout << "\n@athena " << native::J{{"error", e.what()}}.dump() << std::endl;
      return 1;
    }
  }
  QApplication app(argc, argv);
  app.setApplicationName("AthenaCalibration");
  app.setDesktopFileName("Athena");
  app.setWindowIcon(QIcon(":/icon_auto.png"));
  try
  {
    calibration::openWindow(app.arguments().value(1));
    return app.exec();
  }
  catch (std::exception& e)
  {
    QMessageBox::critical(nullptr, "Calibration", e.what());
    return 1;
  }
}
