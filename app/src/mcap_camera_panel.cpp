#include "mcap_camera_panel.h"

#include <QBuffer>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QImageReader>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QStyle>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace
{
constexpr int sliderSteps = 1000000;

struct Tile
{
  QString topic;
  McapParser::Frame frame{};
  QImage image;
  QString error;
};

QImage decode(const QByteArray& bytes, bool multi)
{
  QBuffer buffer;
  buffer.setData(bytes);
  buffer.open(QIODevice::ReadOnly);
  QImageReader reader(&buffer);
  const auto format = reader.format();
  if (format != "jpeg" && format != "png")
    return {};
  const auto size = reader.size();
  if (!size.isValid() || qint64(size.width()) * size.height() > 32000000)
    return {};
  // Ask libjpeg to downscale during decoding. Always keep the full field of view.
  if (multi && (size.width() > 960 || size.height() > 720))
    reader.setScaledSize(size.scaled(960, 720, Qt::KeepAspectRatio));
  return reader.read();
}
} // namespace

// Paint all cameras together so a stereo pair switches in one repaint.
class CameraStrip : public QWidget
{
public:
  using QWidget::QWidget;
  QVector<Tile> tiles;
  qint64 target = 0;
  std::function<void(int)> focusCamera;
  void paintEvent(QPaintEvent*) override
  {
    QPainter p(this);
    p.fillRect(rect(), QColor("#111821"));
    p.setRenderHint(QPainter::SmoothPixmapTransform);
    if (tiles.isEmpty())
    {
      p.setPen(Qt::white);
      p.drawText(rect(), Qt::AlignCenter, "Loading frames...");
      return;
    }
    for (int i = 0; i < tiles.size(); ++i)
    {
      const auto& tile = tiles[i];
      const int w = width() / tiles.size();
      const QRect cell(i * w, 0, w - 1, height());
      const int bar = fontMetrics().height() + 9;
      const QRect area = cell.adjusted(0, bar, 0, 0);
      const auto delta = qint64(tile.frame.usec) - target;
      const bool delayed = std::abs(delta) > 50000;
      p.fillRect(cell.left(), 0, cell.width(), bar, QColor("#243345"));
      p.setPen(Qt::white);
      const auto label = cell.adjusted(8, 0, -8, 0).intersected(QRect(cell.left(), 0, w, bar));
      QString timing;
      if (tile.frame.payloadBytes)
        timing = QString("#%1   %2%3 ms").arg(tile.frame.sequence).arg(delta >= 0 ? "+" : "").arg(delta / 1000., 0, 'f', 2);
      const int space = label.width() - fontMetrics().horizontalAdvance(timing) - 8;
      p.drawText(label, Qt::AlignLeft | Qt::AlignVCenter, fontMetrics().elidedText(tile.topic, Qt::ElideMiddle, space));
      p.setPen(delayed ? QColor("#ffcb73") : QColor("#8ae1cf"));
      p.drawText(label, Qt::AlignRight | Qt::AlignVCenter, timing);
      if (tile.image.isNull() || delayed)
      {
        p.setPen(QColor("#c0cad6"));
        p.drawText(area, Qt::AlignCenter, tile.error.isEmpty() ? "Seeking..." : tile.error);
        continue;
      }
      QRect imageRect(QPoint(), tile.image.size().scaled(area.size(), Qt::KeepAspectRatio));
      imageRect.moveCenter(area.center());
      p.drawImage(imageRect, tile.image);
    }
  }
  void mouseDoubleClickEvent(QMouseEvent* event) override
  {
    if (!tiles.isEmpty() && width() > 0)
      focusCamera(std::min(int(tiles.size()) - 1, int(event->pos().x() * tiles.size() / width())));
  }
};

McapCameraPanel::McapCameraPanel(QWidget* parent) : QWidget(parent)
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(4);
  _strip = new CameraStrip(this);
  _strip->setMinimumHeight(100);
  _strip->setObjectName("cameraFrames");
  _strip->setToolTip("Double-click a camera to enlarge it or return to the multi-camera view.\n"
                     "The offset is frame time minus the plot time.");
  layout->addWidget(_strip, 1);
  auto* row = new QHBoxLayout;
  row->setSpacing(5);
  layout->addLayout(row);
  _view = new QComboBox(this);
  _view->setMinimumContentsLength(13);
  _view->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  _view->setObjectName("cameraView");
  row->addWidget(_view);
  auto* prev = _previous = new QPushButton("◀|", this);
  prev->setToolTip("Previous frame of the first visible camera");
  _play = new QPushButton("Play", this);
  _play->setObjectName("cameraPlay");
  auto* next = _next = new QPushButton("|▶", this);
  next->setToolTip("Next frame of the first visible camera");
  for (auto* button : {prev, _play, next})
  {
    button->setFixedWidth(button == _play ? 66 : 36);
    row->addWidget(button);
  }
  _speed = new QComboBox(this);
  for (double speed : {0.1, 0.25, 0.5, 1., 2., 4.})
    _speed->addItem(QString::number(speed) + "×", speed);
  _speed->setCurrentIndex(3);
  row->addWidget(_speed);
  _slider = new QSlider(Qt::Horizontal, this);
  _slider->setObjectName("cameraSeek");
  _slider->setRange(0, sliderSteps);
  _slider->setPageStep(sliderSteps / 100);
  row->addWidget(_slider, 1);
  _time = new QDoubleSpinBox(this);
  _time->setObjectName("cameraTime");
  _time->setDecimals(6);
  _time->setSuffix(" s");
  _time->setSingleStep(0.01);
  _time->setKeyboardTracking(false);
  row->addWidget(_time);
  _follow = new QCheckBox("Follow hover", this);
  _follow->setChecked(true);
  _follow->setToolTip("Preview while hovering paused plots. Click a curve time to pin it.");
  row->addWidget(_follow);
  auto* hideVideo = _hideVideo = new QPushButton(style()->standardIcon(QStyle::SP_TitleBarCloseButton), "Hide video", this);
  hideVideo->setObjectName("hideCameraVideo");
  hideVideo->setToolTip("Pause and hide video. Use Show video above the plots to reopen it.");
  row->addWidget(hideVideo);
  connect(hideVideo, &QPushButton::clicked, this, &McapCameraPanel::hideRequested);
  _timer = new QTimer(this);
  _timer->setTimerType(Qt::PreciseTimer);
  _timer->setInterval(16);
  connect(_timer, &QTimer::timeout, this, [this] {
    const auto t = _anchor + qRound64(_elapsed.nsecsElapsed() / 1000. * _speed->currentData().toDouble());
    seek(t);
    if (t >= _duration)
    {
      _timer->stop();
      _play->setText("Play");
      seek(_duration);
    }
  });
  connect(_speed, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] {
    _anchor = _position;
    _elapsed.start();
  });
  connect(_slider, &QSlider::sliderPressed, this, &McapCameraPanel::pause);
  connect(_slider, &QSlider::valueChanged, this, [this](int v) {
    pause();
    seek(qRound64(double(v) * _duration / sliderSteps));
  });
  connect(_time, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double t) {
    pause();
    seek(qRound64(t * 1e6));
  });
  connect(prev, &QPushButton::clicked, this, [this] { step(false); });
  connect(next, &QPushButton::clicked, this, [this] { step(true); });
  connect(_play, &QPushButton::clicked, this, &McapCameraPanel::play);
  connect(_view, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &McapCameraPanel::selectView);
  _strip->focusCamera = [this](int i) {
    if (i >= _topics.size())
      return;
    if (_topics.size() > 1)
    {
      _overview = _view->currentIndex();
      _view->setCurrentIndex(_view->findText(_topics[i]));
    }
    else
      _view->setCurrentIndex(_overview);
  };
  hide();
}

McapCameraPanel::~McapCameraPanel()
{
  if (_thread.isRunning())
    QMetaObject::invokeMethod(_worker, [this] { _reader.reset(); }, Qt::BlockingQueuedConnection);
  _thread.quit();
  _thread.wait();
}

void McapCameraPanel::setLog(const McapParser* log, const QString& path, quint64 origin)
{
  pause();
  ++_generation;
  _cameras = log ? &log->cameras() : nullptr;
  _origin = qint64(origin);
  _overview = 0;
  _duration = 0;
  _position = _presented = 0;
  _topics.clear();
  _strip->tiles.clear();
  _strip->update();
  _displayed.clear();
  _path = path;
  if (_thread.isRunning())
    QMetaObject::invokeMethod(_worker, [this] { _reader.reset(); }, Qt::QueuedConnection);
  hide();
  _follow->setChecked(true);
  if (!log)
    return;
  for (const auto& item : log->timeseries())
    if (!item.second.timestamps.empty())
      _duration = std::max(_duration, qint64(item.second.timestamps.back()) - _origin);
  if (!available())
  {
    const QSignalBlocker block(_time);
    _time->setMaximum(_duration / 1e6);
    present(0);
    return;
  }
  if (!_thread.isRunning())
  {
    _worker = new QObject;
    _worker->moveToThread(&_thread);
    connect(&_thread, &QThread::finished, _worker, &QObject::deleteLater);
    _thread.start();
  }
  QStringList images;
  for (const auto& item : *_cameras)
  {
    _duration = std::max(_duration, qint64(item.second.back().usec) - _origin);
    if (item.first.endsWith("/image"))
      images << item.first;
  }
  {
    QSignalBlocker block(_time);
    _time->setMaximum(_duration / 1e6);
  }
  {
    QSignalBlocker block(_view);
    _view->clear();
    if (images.isEmpty())
      for (const auto& item : *_cameras)
        images << item.first;
    if (images.size() > 1)
      _view->addItem("Camera grid", QStringList(images.mid(0, 4)));
    if (images.size() > 2)
      for (int i = 0; i + 1 < images.size(); i += 2)
        _view->addItem(QString("Pair %1 + %2").arg(i).arg(i + 1), QStringList(images.mid(i, 2)));
    for (const auto& item : *_cameras)
      _view->addItem(item.first, QStringList{item.first});
  }
  _position = std::max<qint64>(0, qint64(_cameras->at(images.first()).front().usec) - _origin);
  selectView(0);
}

// Health-only playback reuses the same transport and never requests pixels.
void McapCameraPanel::setPanels(bool video, bool health)
{
  video = video && available();
  if (_video != video)
  {
    pause();
    ++_generation;
    _video = video;
  }
  _strip->setVisible(video);
  _view->setVisible(video);
  _previous->setVisible(video);
  _next->setVisible(video);
  _hideVideo->setVisible(video);
  setMaximumHeight(video ? QWIDGETSIZE_MAX : sizeHint().height());
  setVisible(video || health);
  if (isVisible())
    seek(_position);
}

void McapCameraPanel::selectView(int index)
{
  if (index < 0 || !available())
    return;
  ++_generation;
  _topics = _view->itemData(index).toStringList();
  if (_topics.size() > 1)
    _overview = index;
  _displayed.clear();
  _strip->tiles.clear();
  _strip->update();
  seek(_position);
}

void McapCameraPanel::play()
{
  if (_timer->isActive())
  {
    pause();
    return;
  }
  if (_position >= _duration)
    seek(0);
  _anchor = _position;
  _elapsed.start();
  _timer->start();
  _play->setText("Pause");
}

void McapCameraPanel::pause()
{
  if (_timer->isActive())
    _position = _presented;
  _timer->stop();
  _play->setText("Play");
}

void McapCameraPanel::plotTime(double seconds, bool clicked)
{
  if (!isVisible())
    return;
  if (clicked)
  {
    pause();
    _follow->setChecked(false);
  }
  else if (!_follow->isChecked() || _timer->isActive())
    return;
  seek(qRound64(std::clamp(seconds, 0., _duration / 1e6) * 1e6));
}

void McapCameraPanel::step(bool forward)
{
  pause();
  const auto& frames = _cameras->at(_topics.first());
  const auto target = quint64(_origin + _position);
  const auto* current = McapParser::nearest(frames, target);
  const auto ref = current ? current->usec : target;
  if (forward)
  {
    const auto it = std::upper_bound(frames.begin(), frames.end(), ref,
                                    [](auto t, const auto& f) { return t < f.usec; });
    if (it != frames.end())
      seek(qint64(it->usec) - _origin);
  }
  else
  {
    const auto it = std::lower_bound(frames.begin(), frames.end(), ref,
                                    [](const auto& f, auto t) { return f.usec < t; });
    if (it != frames.begin())
      seek(qint64((it - 1)->usec) - _origin);
  }
}

void McapCameraPanel::seek(qint64 relativeUsec)
{
  _position = std::clamp(relativeUsec, qint64(0), _duration);
  // Scrubbing follows input immediately. During playback the wall clock
  // chooses the next request, but the visible playhead travels with the
  // decoded frames. Slow readers can skip frames without accumulating lag.
  if (!_video || !_timer->isActive())
    present(_position);
  render();
}

void McapCameraPanel::present(qint64 usec)
{
  _presented = usec;
  _strip->target = _origin + usec;
  _strip->update();
  const QSignalBlocker blockTime(_time);
  const QSignalBlocker blockSlider(_slider);
  _time->setValue(usec / 1e6);
  _slider->setValue(_duration ? qRound(double(usec) * sliderSteps / _duration) : 0);
  if (isVisible())
    emit timeChanged(usec / 1e6, true);
}

void McapCameraPanel::hideEvent(QHideEvent* e)
{
  pause();
  emit timeChanged(_position / 1e6, false);
  QWidget::hideEvent(e);
}

void McapCameraPanel::showEvent(QShowEvent* e)
{
  QWidget::showEvent(e);
  seek(_position);
}

void McapCameraPanel::render()
{
  if (!_video || !available() || !isVisible())
    return;
  if (_busy)
    return;
  QVector<qint64> keys;
  QVector<Tile> tiles;
  for (const auto& name : _topics)
  {
    Tile tile;
    tile.topic = name;
    const auto* f = McapParser::nearest(_cameras->at(name), _origin + _position);
    keys << (f ? qint64(f->usec) : -1);
    if (f)
      tile.frame = *f;
    else
      tile.error = "No frame within 50 ms";
    tiles << tile;
  }
  if (keys == _displayed)
  {
    if (_timer->isActive() && _position != _presented)
      present(_position);
    return;
  }

  // Only one group is in flight. Coalesce subsequent mouse events and
  // timer ticks into a single request for the latest time on completion.
  _busy = true;
  const auto requested = _position;
  const auto generation = _generation;
  const auto path = _path;
  QMetaObject::invokeMethod(_worker, [this, tiles, keys, generation, path, requested]() mutable {
    for (auto& tile : tiles)
    {
      if (!tile.error.isEmpty())
        continue;
      try
      {
        if (!_reader)
          _reader = std::make_unique<McapImageReader>(path);
        tile.image = decode(_reader->imageBytes(tile.frame), tiles.size() > 1);
        if (tile.image.isNull())
          tile.error = "Unsupported or damaged image";
      }
      catch (const std::exception& e)
      {
        tile.error = QString::fromUtf8(e.what());
      }
    }
    QMetaObject::invokeMethod(this, [this, tiles, keys, generation, requested] {
      _busy = false;
      if (_generation == generation)
      {
        // During a continuous scrub, different requests often point to
        // the same camera frames. Publish only frames still matching the
        // current selection, even if the pointer moved within that frame.
        bool current = true;
        if (!_timer->isActive() && requested != _position)
        {
          for (int i = 0; i < keys.size(); ++i)
          {
            const auto* f = McapParser::nearest(_cameras->at(_topics[i]), _origin + _position);
            if (keys[i] != (f ? qint64(f->usec) : -1))
            {
              current = false;
              break;
            }
          }
        }
        if (current)
        {
          _displayed = keys;
          _strip->tiles = tiles;
          present(_timer->isActive() ? requested : _position);
        }
      }
      render();
    }, Qt::QueuedConnection);
  }, Qt::QueuedConnection);
}
