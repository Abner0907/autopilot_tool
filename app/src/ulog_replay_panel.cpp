#include "ulog_replay_panel.h"
#include "screen_scaling.h"

#include <QCheckBox>
#include <QComboBox>
#include <QEvent>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>

#include <cmath>

#include <QSplitter>

#include "ulog_map_widget.h"
#include "ulog_replay_overlays.h"
#include "ulog_replay_track.h"

namespace
{
// Playback rates offered in the transport bar.
const double kSpeeds[] = { 0.25, 0.5, 1.0, 2.0, 4.0, 10.0 };
constexpr int kDefaultSpeedIndex = 2;  // 1x

// ~30 fps: fast enough to look continuous, cheap enough that a full map
// repaint per frame stays comfortable.
constexpr int kFrameIntervalMs = 33;

// How long to wait for a frame to be painted before giving up on it and
// producing the next one anyway. Without a backstop the replay would stop
// dead whenever the map cannot paint at all - the window minimised, the
// tab switched away - since the paint that re-arms the timer never comes.
constexpr int kFrameTimeoutMs = 250;

// The most the replay may advance in one frame. Playback follows the wall
// clock so that a slow frame does not slow the flight down, but a long
// stall - a window being dragged between screens, a burst of tile
// decoding - would otherwise teleport it seconds ahead. Dropping the
// excess costs a little accuracy against the wall clock and keeps the
// replay something you can watch.
constexpr double kMaxFrameAdvanceSec = 0.25;

// Set AUTOPILOT_TOOLS_REPLAY_DEBUG=1 to have playback report, once a
// second, how many frames it produced, how many of them the map actually
// drew, and how far the replay clock drifted from the wall clock. It is
// the difference between "the replay is slow" and "the replay is fine but
// only every tenth frame reaches the screen", which is not something a
// screen recording can tell you.
bool replayDebugEnabled()
{
  static const bool on = !qEnvironmentVariableIsEmpty("AUTOPILOT_TOOLS_REPLAY_DEBUG");
  return on;
}

QString formatTime(double seconds)
{
  if (seconds < 0.0 || std::isnan(seconds))
  {
    seconds = 0.0;
  }
  const int minutes = static_cast<int>(seconds) / 60;
  const double rest = seconds - minutes * 60;
  return QString("%1:%2").arg(minutes).arg(rest, 4, 'f', 1, QChar('0'));
}
}  // namespace

ULogReplayPanel::ULogReplayPanel(QWidget* parent) : QWidget(parent)
{
  // The replay content sits in a splitter so the viewer's plot area can
  // be dropped in underneath it - watching the model and reading the
  // curves at the same instant is the point of the replay.
  auto* outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  _splitter = new QSplitter(Qt::Vertical, this);
  outer->addWidget(_splitter);

  auto* content = new QWidget(_splitter);
  _splitter->addWidget(content);
  auto* layout = new QVBoxLayout(content);

  // --- top toolbar ---------------------------------------------------
  auto* toolbar = new QHBoxLayout;
  toolbar->addWidget(new QLabel("Map:", this));
  _mapSourceCombo = new QComboBox(this);
  for (int i = ULogMapWidget::GoogleHybrid; i <= ULogMapWidget::AMapSatellite; ++i)
  {
    _mapSourceCombo->addItem(ULogMapWidget::mapSourceName(static_cast<ULogMapWidget::MapSource>(i)), i);
  }
  connect(_mapSourceCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          &ULogReplayPanel::onMapSourceChanged);
  toolbar->addWidget(_mapSourceCombo);

  _followCheck = new QCheckBox("Camera tracks vehicle", this);
  toolbar->addWidget(_followCheck);

  _showPlotsCheck = new QCheckBox("Show plots", this);
  _showPlotsCheck->setToolTip("Show the Plot tab's curves under the replay, with the playback marker on them.");
  connect(_showPlotsCheck, &QCheckBox::toggled, this, &ULogReplayPanel::plotAreaRequested);
  toolbar->addWidget(_showPlotsCheck);

  // Zooming and panning can leave the flight off screen - especially in
  // 3D, where there is no obvious "back" - so both ways home are one
  // click away, and the marker itself is signposted while it is off view.
  auto* fitButton = new QPushButton("Fit track", this);
  fitButton->setToolTip("Frame the whole flight path.");
  connect(fitButton, &QPushButton::clicked, this, [this]() { _map->zoomToTrack(); });
  toolbar->addWidget(fitButton);

  // Measure tool: distances and areas read straight off the map, for
  // sizing a survey area or checking how far a landing missed by.
  _measureButton = new QPushButton("Measure", this);
  _measureButton->setCheckable(true);
  _measureButton->setToolTip("Click the map to lay out a path: each leg is labelled with its length,\n"
                             "and from three points on, the enclosed area is measured too.\n"
                             "Double-click finishes it; the next click starts a new one.\n"
                             "Right-click or Backspace undoes a point, Esc clears it.\n"
                             "Dragging still pans the map.");
  toolbar->addWidget(_measureButton);

  _coordButton = new QPushButton("Coordinates", this);
  _coordButton->setCheckable(true);
  _coordButton->setToolTip("Click the map to read out a position in WGS-84, the datum the log records.\n"
                           "Clicking on the flight path reads that logged fix, with its time and altitude.\n"
                           "Double-click copies the coordinates, right-click clears the pin, Esc leaves.");
  toolbar->addWidget(_coordButton);

  auto* findButton = new QPushButton("Find vehicle", this);
  findButton->setToolTip("Re-centre on the replay marker, keeping the current zoom.");
  connect(findButton, &QPushButton::clicked, this, [this]() { _map->centreOnVehicle(); });
  toolbar->addWidget(findButton);

  // 3D view: the same tiles on a tilted ground plane, with the track
  // lifted to its logged altitude. Right-drag on the map orbits.
  _view3dCheck = new QCheckBox("3D", this);
  _view3dCheck->setToolTip("Tilt the map and draw the track at its logged altitude.\n"
                           "Right-drag on the map to change the tilt and bearing;\n"
                           "click the compass to face north again.");
  toolbar->addWidget(_view3dCheck);

  _tiltLabel = new QLabel("Tilt:", this);
  toolbar->addWidget(_tiltLabel);
  _tiltSlider = new QSlider(Qt::Horizontal, this);
  _tiltSlider->setRange(0, 70);
  _tiltSlider->setValue(55);
  _tiltSlider->setFixedWidth(ScreenScaling::scaled(80));
  toolbar->addWidget(_tiltSlider);

  _altScaleLabel = new QLabel("Alt x2.0:", this);
  toolbar->addWidget(_altScaleLabel);
  _altScaleSlider = new QSlider(Qt::Horizontal, this);
  // Tenths of a factor: a 30 m climb over a 100 m course is a barely
  // visible bump at true scale.
  _altScaleSlider->setRange(5, 100);
  _altScaleSlider->setValue(20);
  _altScaleSlider->setFixedWidth(ScreenScaling::scaled(80));
  toolbar->addWidget(_altScaleSlider);

  toolbar->addWidget(new QLabel("Model size:", this));
  _modelSizeSlider = new QSlider(Qt::Horizontal, this);
  _modelSizeSlider->setRange(14, 90);
  _modelSizeSlider->setValue(44);
  _modelSizeSlider->setFixedWidth(ScreenScaling::scaled(90));
  toolbar->addWidget(_modelSizeSlider);

  _summaryLabel = new QLabel("No log loaded.", this);
  toolbar->addWidget(_summaryLabel, /*stretch=*/1);
  layout->addLayout(toolbar);

  // --- map, with the overlays floating on top of it ------------------
  _map = new ULogMapWidget(this);
  _map->installEventFilter(this);
  layout->addWidget(_map, /*stretch=*/1);

  _attitude = new ULogAttitudeWidget(_map);
  _leftStick = new ULogStickWidget("Throttle / Yaw", /*verticalSelfCentring=*/false, _map);
  _rightStick = new ULogStickWidget("Pitch / Roll", /*verticalSelfCentring=*/true, _map);

  _modeLabel = new QLabel(_map);
  _modeLabel->setAlignment(Qt::AlignCenter);
  _modeLabel->setAttribute(Qt::WA_TransparentForMouseEvents);
  // Same slab as the painted overlays next to it.
  _modeLabel->setStyleSheet("background-color: rgba(28, 31, 38, 205);"
                            "border: 1px solid rgba(255, 255, 255, 40);"
                            "border-radius: 8px; color: #e6e9ef; font-weight: bold;");

  connect(_measureButton, &QPushButton::toggled, _map, &ULogMapWidget::setMeasureMode);
  // Esc on the map turns the tool off, and turning one tool on turns the
  // other off; the buttons have to follow both.
  connect(_map, &ULogMapWidget::measureModeChanged, _measureButton, &QPushButton::setChecked);
  connect(_coordButton, &QPushButton::toggled, _map, &ULogMapWidget::setPointInfoMode);
  connect(_map, &ULogMapWidget::pointInfoModeChanged, _coordButton, &QPushButton::setChecked);

  connect(_followCheck, &QCheckBox::toggled, this, [this](bool on) { _map->setFollowVehicle(on); });
  connect(_modelSizeSlider, &QSlider::valueChanged, this, [this](int value) { _map->setVehicleIconSize(value); });
  _map->setVehicleIconSize(_modelSizeSlider->value());

  connect(_view3dCheck, &QCheckBox::toggled, this, [this](bool on) {
    _map->setViewMode(on ? ULogMapWidget::Tilted3D : ULogMapWidget::Flat2D);
    _tiltLabel->setEnabled(on);
    _tiltSlider->setEnabled(on);
    _altScaleLabel->setEnabled(on);
    _altScaleSlider->setEnabled(on);
  });
  connect(_tiltSlider, &QSlider::valueChanged, this, [this](int value) { _map->setTilt(value); });
  connect(_altScaleSlider, &QSlider::valueChanged, this, [this](int value) {
    const double factor = value / 10.0;
    _map->setAltitudeScale(factor);
    _altScaleLabel->setText(QString("Alt x%1:").arg(factor, 0, 'f', 1));
  });
  _map->setTilt(_tiltSlider->value());
  _map->setAltitudeScale(_altScaleSlider->value() / 10.0);
  // The 3D controls only mean anything once the view is tilted.
  _tiltLabel->setEnabled(false);
  _tiltSlider->setEnabled(false);
  _altScaleLabel->setEnabled(false);
  _altScaleSlider->setEnabled(false);

  // --- transport bar -------------------------------------------------
  auto* transport = new QHBoxLayout;
  _playButton = new QPushButton("Play", this);
  _playButton->setFixedWidth(ScreenScaling::scaled(80));
  connect(_playButton, &QPushButton::clicked, this, &ULogReplayPanel::onPlayPause);
  transport->addWidget(_playButton);

  _restartButton = new QPushButton("Restart", this);
  connect(_restartButton, &QPushButton::clicked, this, [this]() { setTime(0.0); });
  transport->addWidget(_restartButton);

  _timeSlider = new QSlider(Qt::Horizontal, this);
  _timeSlider->setRange(0, 0);
  connect(_timeSlider, &QSlider::sliderMoved, this, &ULogReplayPanel::onSliderMoved);
  // valueChanged also fires for clicks on the groove, which is how most
  // people scrub; sliderMoved alone would miss those.
  connect(_timeSlider, &QSlider::valueChanged, this, [this](int value) {
    if (!_timeSlider->isSliderDown())
    {
      onSliderMoved(value);
    }
  });
  transport->addWidget(_timeSlider, /*stretch=*/1);

  _timeLabel = new QLabel("0:00.0 / 0:00.0", this);
  transport->addWidget(_timeLabel);

  transport->addWidget(new QLabel("Speed:", this));
  _speedCombo = new QComboBox(this);
  for (double speed : kSpeeds)
  {
    _speedCombo->addItem(QString("%1x").arg(speed), speed);
  }
  _speedCombo->setCurrentIndex(kDefaultSpeedIndex);
  _speed = kSpeeds[kDefaultSpeedIndex];
  connect(_speedCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &ULogReplayPanel::onSpeedChanged);
  transport->addWidget(_speedCombo);
  layout->addLayout(transport);

  _timer = new QTimer(this);
  // One shot, re-armed per frame (see onTick/eventFilter), and precise:
  // a coarse timer is free to be grouped with whatever else the platform
  // has pending, which shows up as uneven playback.
  _timer->setSingleShot(true);
  _timer->setTimerType(Qt::PreciseTimer);
  _timer->setInterval(kFrameIntervalMs);
  connect(_timer, &QTimer::timeout, this, &ULogReplayPanel::onTick);

  auto* playShortcut = new QShortcut(QKeySequence(Qt::Key_Space), this);
  playShortcut->setContext(Qt::WidgetWithChildrenShortcut);
  connect(playShortcut, &QShortcut::activated, this, &ULogReplayPanel::onPlayPause);

  setTrack(nullptr);
}

void ULogReplayPanel::setPlotArea(QWidget* plots)
{
  if (_plotArea == plots)
  {
    return;
  }
  _plotArea = plots;
  if (plots)
  {
    _splitter->addWidget(plots);
    plots->show();
    // Two thirds replay, one third plots: the replay is what is being
    // watched, the curves are the detail alongside it.
    _splitter->setSizes({ height() * 2 / 3, height() / 3 });
  }
  if (_showPlotsCheck->isChecked() != (plots != nullptr))
  {
    const QSignalBlocker blocker(_showPlotsCheck);
    _showPlotsCheck->setChecked(plots != nullptr);
  }
}

bool ULogReplayPanel::showsPlots() const
{
  return _plotArea != nullptr;
}

void ULogReplayPanel::setTrack(const ULogReplayTrack* track)
{
  setPlaying(false);
  _track = (track && !track->isEmpty()) ? track : nullptr;

  _map->clearTrack();
  if (_track)
  {
    _map->setTrack(_track->fixes());
  }

  const double duration = _track ? _track->duration() : 0.0;
  _timeSlider->setRange(0, static_cast<int>(duration * 1000.0));
  _timeSlider->setEnabled(_track != nullptr);
  _playButton->setEnabled(_track != nullptr);
  _restartButton->setEnabled(_track != nullptr);

  updateSummary();
  setTime(0.0);
  layoutOverlays();
}

void ULogReplayPanel::updateSummary()
{
  if (!_track)
  {
    _summaryLabel->setText("No replayable data in this log.");
    return;
  }

  // Say which topic feeds each channel, so a log that replays without
  // sticks (or without a track) explains itself.
  const QString position = _track->hasPosition() ? _track->positionTopic() : QString("-");
  const QString attitude = _track->hasAttitude() ? _track->attitudeTopic() : QString("-");
  const QString sticks = _track->hasSticks() ? _track->sticksTopic() : QString("-");
  const QString mode = _track->hasMode() ? _track->modeTopic() : QString("-");
  _summaryLabel->setText(QString("position: %1  |  attitude: %2  |  sticks: %3  |  mode: %4  |  %5 s")
                              .arg(position)
                              .arg(attitude)
                              .arg(sticks)
                              .arg(mode)
                              .arg(_track->duration(), 0, 'f', 1));
}

void ULogReplayPanel::onPlayPause()
{
  if (!_track)
  {
    return;
  }
  // Hitting play at the very end restarts, which is what every media
  // player does and saves a trip to the Restart button.
  if (!_playing && _time >= _track->duration() - 1e-3)
  {
    setTime(0.0);
  }
  setPlaying(!_playing);
}

void ULogReplayPanel::setPlaying(bool playing)
{
  _playing = playing && _track != nullptr;
  _playButton->setText(_playing ? "Pause" : "Play");
  _framePending = false;
  if (_playing)
  {
    _wallClock.restart();
    _timer->start(kFrameIntervalMs);
  }
  else
  {
    _timer->stop();
  }
}

void ULogReplayPanel::onTick()
{
  if (!_track)
  {
    setPlaying(false);
    return;
  }
  // Advance by real elapsed time rather than the nominal interval, so the
  // replay keeps wall-clock pace even when a frame is late - but never by
  // more than one stall's worth at a time.
  const double elapsed = std::min(_wallClock.restart() / 1000.0, kMaxFrameAdvanceSec);
  double next = _time + elapsed * _speed;
  const bool finished = next >= _track->duration();
  if (finished)
  {
    next = _track->duration();
    setPlaying(false);
  }

  // Marked before the state is pushed out: setTime() schedules the
  // repaints whose arrival re-arms the timer.
  _framePending = _playing;
  ++_framesProduced;
  setTime(next);

  if (replayDebugEnabled())
  {
    if (!_debugClock.isValid())
    {
      _debugClock.start();
      _debugStartTime = _time;
    }
    else if (_debugClock.elapsed() >= 1000)
    {
      const double wall = _debugClock.restart() / 1000.0;
      qInfo("replay: %d frames produced, %d painted in %.2f s wall; replay advanced %.2f s at %.2gx",
            _framesProduced, _framesPainted, wall, _time - _debugStartTime, _speed);
      _framesProduced = 0;
      _framesPainted = 0;
      _debugStartTime = _time;
    }
  }

  if (_playing)
  {
    // The backstop only. The frame's own paint normally re-arms the timer
    // first (eventFilter), which is what keeps one frame from being
    // started before the last one is on screen.
    _timer->start(kFrameTimeoutMs);
  }
}

void ULogReplayPanel::onSliderMoved(int valueMs)
{
  const double seconds = valueMs / 1000.0;
  if (std::abs(seconds - _time) > 1e-6)
  {
    setTime(seconds);
  }
}

void ULogReplayPanel::onSpeedChanged(int index)
{
  _speed = _speedCombo->itemData(index).toDouble();
  _wallClock.restart();
}

void ULogReplayPanel::onMapSourceChanged(int index)
{
  if (index >= 0)
  {
    _map->setMapSource(static_cast<ULogMapWidget::MapSource>(_mapSourceCombo->itemData(index).toInt()));
  }
}

void ULogReplayPanel::setTime(double seconds)
{
  const double duration = _track ? _track->duration() : 0.0;
  _time = std::max(0.0, std::min(duration, seconds));

  const QSignalBlocker blocker(_timeSlider);
  _timeSlider->setValue(static_cast<int>(_time * 1000.0));
  _timeLabel->setText(formatTime(_time) + " / " + formatTime(duration));

  refreshState();
  emit timeChanged(_time);
}

void ULogReplayPanel::refreshState()
{
  if (!_track)
  {
    _map->setVehicle(0.0, 0.0, 0.0, 0.0, false);
    _attitude->setAttitude(0.0, 0.0, 0.0, false);
    _attitude->setReadouts(std::nan(""), std::nan(""));
    _leftStick->setValues(0.0, 0.0, false);
    _rightStick->setValues(0.0, 0.0, false);
    _modeLabel->setText(QString());
    return;
  }

  const ULogReplayState state = _track->stateAt(_time);

  // Without attitude the marker still moves, just without a heading.
  _map->setVehicle(state.lat, state.lon, state.altMeters, state.hasAttitude ? state.yawDeg : 0.0,
                   state.hasPosition);
  _attitude->setAttitude(state.rollDeg, state.pitchDeg, state.yawDeg, state.hasAttitude);
  _attitude->setReadouts(state.hasPosition ? state.altMeters : std::nan(""), std::nan(""));

  // Throttle rests at the bottom of its gate, so it is passed through the
  // same -1..1 axis as the self-centring sticks.
  _leftStick->setValues(state.stickYaw, state.stickThrottle * 2.0 - 1.0, state.hasSticks);
  _rightStick->setValues(state.stickRoll, state.stickPitch, state.hasSticks);

  _modeLabel->setText(state.hasMode ? state.modeName : QString("No flight mode logged"));
}

bool ULogReplayPanel::eventFilter(QObject* watched, QEvent* event)
{
  if (watched == _map && event->type() == QEvent::Resize)
  {
    layoutOverlays();
  }

  // The map has drawn the frame that was just produced, so the next one
  // can be scheduled - at whatever is left of this frame's budget, or
  // immediately when drawing it already took longer than that. Pacing
  // playback on the frames that actually reach the screen is what stops
  // the timer from queueing frames faster than they can be drawn.
  if (watched == _map && event->type() == QEvent::Paint && _playing && _framePending)
  {
    _framePending = false;
    ++_framesPainted;
    const qint64 sinceTick = _wallClock.elapsed();
    _timer->start(static_cast<int>(std::max<qint64>(1, kFrameIntervalMs - sinceTick)));
  }

  return QWidget::eventFilter(watched, event);
}

void ULogReplayPanel::layoutOverlays()
{
  // One bottom-right stack, as in flight_review's 3D view: model on top,
  // the two sticks under it, the flight mode along the bottom.
  const int margin = 10;
  const int gap = 8;
  const int stripHeight = 18;  // the map's own attribution strip
  const int modeHeight = 26;

  const int stickWidth = std::max(96, std::min(150, static_cast<int>(_map->width() * 0.16)));
  const int stickHeight = stickWidth + 18;
  const int blockWidth = 2 * stickWidth + gap;
  const int left = _map->width() - margin - blockWidth;

  const int modeTop = _map->height() - stripHeight - margin - modeHeight;
  _modeLabel->setGeometry(left, modeTop, blockWidth, modeHeight);

  const int stickTop = modeTop - gap - stickHeight;
  _leftStick->setGeometry(left, stickTop, stickWidth, stickHeight);
  _rightStick->setGeometry(left + stickWidth + gap, stickTop, stickWidth, stickHeight);

  // The model takes whatever height is left above the sticks, within
  // reason, so it stays usable on a short window.
  const int attitudeHeight =
      std::max(120, std::min(static_cast<int>(blockWidth * 0.72), stickTop - gap - margin));
  _attitude->setGeometry(left, stickTop - gap - attitudeHeight, blockWidth, attitudeHeight);
}
