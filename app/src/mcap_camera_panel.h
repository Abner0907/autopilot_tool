#pragma once

#include "mcap_parser.h"

#include <QElapsedTimer>
#include <QThread>
#include <QWidget>
#include <memory>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QSlider;
class QPushButton;
class QTimer;
class CameraStrip;

class McapCameraPanel : public QWidget
{
  Q_OBJECT
public:
  explicit McapCameraPanel(QWidget* parent);
  ~McapCameraPanel() override;
  void setLog(const McapParser* log, const QString& path, quint64 origin);
  void plotTime(double seconds, bool clicked);
  void pause();
  void setPanels(bool video, bool health);
  double presentedTime() const { return _presented / 1e6; }
  bool available() const { return _cameras && !_cameras->empty(); }

signals:
  void hideRequested();
  void timeChanged(double seconds, bool visible);

protected:
  void hideEvent(QHideEvent*) override;
  void showEvent(QShowEvent*) override;

private:
  void selectView(int index);
  void seek(qint64 relativeUsec);
  void step(bool forward);
  void render();
  void play();
  void present(qint64 usec);

  CameraStrip* _strip;
  QComboBox* _view;
  QComboBox* _speed;
  QCheckBox* _follow;
  QSlider* _slider;
  QDoubleSpinBox* _time;
  QPushButton* _play;
  QPushButton* _previous;
  QPushButton* _next;
  QPushButton* _hideVideo;
  bool _video = false;
  QTimer* _timer;
  QElapsedTimer _elapsed;
  qint64 _anchor = 0;
  qint64 _origin = 0;
  qint64 _duration = 0;
  qint64 _position = 0;
  qint64 _presented = 0;

  // Only the GUI thread touches the index. The worker receives copies of
  // frame addresses and owns the reader and its decompression cache.
  const McapParser::Cameras* _cameras = nullptr;
  int _overview = 0;
  QStringList _topics;
  QString _path;
  QThread _thread;
  QObject* _worker = nullptr;
  std::unique_ptr<McapImageReader> _reader;
  bool _busy = false;
  quint64 _generation = 0;
  QVector<qint64> _displayed;
};
