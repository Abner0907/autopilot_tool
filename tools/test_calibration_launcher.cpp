// Exercise both press types delivered when the version badge is clicked rapidly.
// Cancel the real dialog so this test never needs an unlock credential.
#include "calibration_feature.h"
#include "calibration/launcher.h"
#include <QApplication>
#include <QInputDialog>
#include <QLabel>
#include <QTest>
#include <QTimer>

int main(int argc, char** argv)
{
  static_assert(ATHENA_ENABLE_VIO_CALIBRATION, "Calibration launcher disabled");
  QApplication app(argc, argv);
  QLabel badge("Athena version");
  auto& launcher = calibration::Launcher::instance();
  launcher.watchVersion(&badge, &badge);
  badge.show();
  app.processEvents();

  int prompts = 0;
  QTimer closer;
  QObject::connect(&closer, &QTimer::timeout, [&] {
    if (auto* dialog = qobject_cast<QInputDialog*>(app.activeModalWidget()))
    {
      ++prompts;
      dialog->reject();
    }
  });
  closer.start(5);
  for (int i = 0; i < 10; ++i)
  {
    if (i % 2)
      QTest::mouseDClick(&badge, Qt::LeftButton);
    else
      QTest::mouseClick(&badge, Qt::LeftButton);
    QTest::qWait(15);
    if (prompts != (i == 9 ? 1 : 0) || launcher.isUnlocked())
      return 1;
  }
  return 0;
}
