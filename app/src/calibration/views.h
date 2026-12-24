#pragma once
#include <QJsonArray>
#include <QJsonObject>
#include <QWidget>
#include <functional>
class QTableWidget;
class QLabel;
class QTextBrowser;
namespace calibration
{
class Timeline : public QWidget
{
public:
  QJsonObject scan;
  QJsonArray selected;
  std::function<void(double, double)> change;
  void paintEvent(QPaintEvent*) override;
  void mousePressEvent(QMouseEvent*) override;
  void mouseMoveEvent(QMouseEvent*) override;
  void mouseReleaseEvent(QMouseEvent*) override;

private:
  int dragging = -1;
  double seconds(int x) const;
};
void showImages(QWidget* parent, const QJsonObject& result, std::function<void(double)> seek = {});
void showScan(QWidget* parent, const QJsonObject& scan, bool joint,
              std::function<void(bool, double, double)> select);
struct RigView : QWidget
{
  explicit RigView(QWidget* parent);
  void display(const QJsonObject& data);

private:
  class Scene* scene;
  class QTableWidget* table;
  class QLabel* stats;
  class QTextBrowser* details;
};
} // namespace calibration
