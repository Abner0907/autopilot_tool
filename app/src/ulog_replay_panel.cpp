#include "ulog_replay_panel.h"
#include "screen_scaling.h"

#include <QAbstractListModel>
#include <QCheckBox>
#include <QComboBox>
#include <QEvent>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QListView>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSlider>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <limits>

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

QString formatTime(double seconds, int precision = 1)
{
  if (seconds < 0.0 || std::isnan(seconds))
  {
    seconds = 0.0;
  }
  const double precisionScale = precision == 3 ? 1000.0 : 10.0;
  seconds = std::round(seconds * precisionScale) / precisionScale;
  const auto minutes = static_cast<qint64>(seconds / 60.0);
  const double rest = seconds - minutes * 60;
  return QString("%1:%2").arg(minutes).arg(rest, precision + 3, 'f', precision, QChar('0'));
}
}  // namespace

class ULogReplayMessageModel final : public QAbstractListModel
{
public:
  using QAbstractListModel::QAbstractListModel;

  void setTrack(const ULogReplayTrack* track)
  {
    beginResetModel();
    _track = track;
    _count = 0;
    endResetModel();
  }

  void setTime(double time)
  {
    const int count = _track ? _track->messageCountAt(time) : 0;
    if (count > _count)
    {
      beginInsertRows({}, _count, count - 1);
      _count = count;
      endInsertRows();
    }
    else if (count < _count)
    {
      beginRemoveRows({}, count, _count - 1);
      _count = count;
      endRemoveRows();
    }
  }

  int rowCount(const QModelIndex& parent = {}) const override
  {
    return parent.isValid() ? 0 : _count;
  }

  QVariant data(const QModelIndex& index, int role) const override
  {
    if (!index.isValid() || index.row() >= _count)
    {
      return {};
    }
    const ULogReplayMessage& message = _track->messages()[index.row()];
    if (role == Qt::DisplayRole)
    {
      return QString("%1  [%2]  %3").arg(formatTime(message.timeSec, 3),
                                         LogSource::MessageLog::levelName(message.level), message.text);
    }
    if (role == Qt::ForegroundRole)
    {
      return flightMessageColor(message.level);
    }
    return {};
  }

private:
  const ULogReplayTrack* _track = nullptr;
  int _count = 0;
};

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
  content->setObjectName("replayContent");
  content->setStyleSheet(flightViewStyleSheet());

  auto* layout = new QVBoxLayout(content);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(0);

  auto* header = new QFrame(content);
  header->setObjectName("replayHeader");
  auto* headerLayout = new QHBoxLayout(header);
  headerLayout->setContentsMargins(8, 4, 8, 4);
  header->setFixedHeight(ScreenScaling::scaled(50));
  auto* preferencesButton = new QPushButton("Preferences", header);
  preferencesButton->setCheckable(true);
  headerLayout->addWidget(preferencesButton);
  _status = new ULogReplayStatus(header);
  headerLayout->addWidget(_status, 1);
  _view3dButton = new QPushButton("3D", header);
  _view3dButton->setCheckable(true);
  _view3dButton->setToolTip("Switch between the flat map and the tilted 3D view. Right-drag to orbit in 3D.");
  headerLayout->addWidget(_view3dButton);
  layout->addWidget(header);

  _map = new ULogMapWidget(content);
  _map->setScaleBarVisible(true);
  _map->installEventFilter(this);
  layout->addWidget(_map, 1);

  _hud = new ULogReplayHud(_map);
  _leftStick = new ULogStickWidget("Throttle / Yaw", false, _map);
  _rightStick = new ULogStickWidget("Pitch / Roll", true, _map);
  _rcPanel = new ULogReplayRcPanel(_map);

  _mapNotice = new QLabel(_map);
  _mapNotice->setObjectName("replayMapNotice");
  _mapNotice->setAttribute(Qt::WA_TransparentForMouseEvents);
  _mapNotice->setAlignment(Qt::AlignCenter);

  _messagePanel = new QFrame(_map);
  _messagePanel->setObjectName("replayMessagePanel");
  auto* messages = new QVBoxLayout(_messagePanel);
  messages->setContentsMargins(9, 6, 9, 6);
  messages->setSpacing(4);
  auto* messageTitle = new QLabel("STATUSTEXT", _messagePanel);
  messageTitle->setObjectName("replayMessageTitle");
  messages->addWidget(messageTitle);
  _messagePlaceholder = new QLabel("Waiting for recorded messages", _messagePanel);
  _messagePlaceholder->setObjectName("replayMessagePlaceholder");
  _messagePlaceholder->setWordWrap(true);
  messages->addWidget(_messagePlaceholder, 1, Qt::AlignTop);
  _messageView = new QListView(_messagePanel);
  _messageView->setObjectName("replayMessages");
  _messageView->setAccessibleName("Recorded flight messages");
  _messageView->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  _messageView->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
  _messageView->setWordWrap(true);
  _messageView->setTextElideMode(Qt::ElideNone);
  _messageView->setResizeMode(QListView::Adjust);
  _messageModel = new ULogReplayMessageModel(_messageView);
  _messageView->setModel(_messageModel);
  messages->addWidget(_messageView, 1);

  _mapTools = new QFrame(_map);
  _mapTools->setObjectName("replayTools");
  auto* tools = new QVBoxLayout(_mapTools);
  tools->setContentsMargins(3, 3, 3, 3);
  tools->setSpacing(2);
  auto* findButton = makeFlightMapTool(_mapTools, FlightMapTool::Vehicle, "Vehicle", "Centre the map on the current replay position.");
  connect(findButton, &QToolButton::clicked, _map, &ULogMapWidget::centreOnVehicle);
  tools->addWidget(findButton);
  auto* fitButton = makeFlightMapTool(_mapTools, FlightMapTool::Track, "Track", "Fit the whole flight path on the map.");
  connect(fitButton, &QToolButton::clicked, _map, &ULogMapWidget::zoomToTrack);
  tools->addWidget(fitButton);
  auto* measureButton = makeFlightMapTool(_mapTools, FlightMapTool::Measure, "Measure",
                                    "Click to measure a path or area. Double-click finishes, Esc clears.");
  measureButton->setCheckable(true);
  connect(measureButton, &QToolButton::toggled, _map, &ULogMapWidget::setMeasureMode);
  connect(_map, &ULogMapWidget::measureModeChanged, measureButton, &QToolButton::setChecked);
  tools->addWidget(measureButton);
  auto* coordButton = makeFlightMapTool(_mapTools, FlightMapTool::Coordinates, "Coords",
                                  "Click for WGS-84 coordinates or the nearest logged fix. Double-click copies, Esc clears.");
  coordButton->setCheckable(true);
  connect(coordButton, &QToolButton::toggled, _map, &ULogMapWidget::setPointInfoMode);
  connect(_map, &ULogMapWidget::pointInfoModeChanged, coordButton, &QToolButton::setChecked);
  tools->addWidget(coordButton);
  _mapTools->adjustSize();

  _preferences = new QScrollArea(_map);
  _preferences->setObjectName("replayPreferences");
  _preferences->setWidgetResizable(true);
  _preferences->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto* preferenceFields = new QWidget;
  preferenceFields->setObjectName("replayPreferenceFields");
  auto* preferences = new QFormLayout(preferenceFields);
  preferences->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
  _preferences->hide();
  _mapSourceCombo = new QComboBox(preferenceFields);
  _mapSourceCombo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  _mapSourceCombo->setMinimumContentsLength(12);
  for (int i = ULogMapWidget::GoogleHybrid; i <= ULogMapWidget::AMapSatellite; ++i)
  {
    _mapSourceCombo->addItem(ULogMapWidget::mapSourceName(static_cast<ULogMapWidget::MapSource>(i)), i);
  }
  preferences->addRow("Map source", _mapSourceCombo);
  connect(_mapSourceCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          &ULogReplayPanel::onMapSourceChanged);

  auto* followCheck = new QCheckBox("Follow vehicle", preferenceFields);
  preferences->addRow(followCheck);
  connect(followCheck, &QCheckBox::toggled, _map, &ULogMapWidget::setFollowVehicle);

  auto* tiltLabel = new QLabel("Tilt", preferenceFields);
  auto* tiltSlider = new QSlider(Qt::Horizontal, preferenceFields);
  tiltSlider->setRange(0, 70);
  tiltSlider->setValue(55);
  preferences->addRow(tiltLabel, tiltSlider);
  connect(tiltSlider, &QSlider::valueChanged, _map, &ULogMapWidget::setTilt);
  connect(_map, &ULogMapWidget::tiltChanged, tiltSlider, [tiltSlider](double degrees) {
    const QSignalBlocker blocker(tiltSlider);
    tiltSlider->setValue(qRound(degrees));
  });
  _map->setTilt(tiltSlider->value());

  auto* altScaleLabel = new QLabel("Altitude ×2.0", preferenceFields);
  auto* altScaleSlider = new QSlider(Qt::Horizontal, preferenceFields);
  altScaleSlider->setRange(5, 100);
  altScaleSlider->setValue(20);
  preferences->addRow(altScaleLabel, altScaleSlider);
  connect(altScaleSlider, &QSlider::valueChanged, this, [this, altScaleLabel](int value) {
    const double factor = value / 10.0;
    _map->setAltitudeScale(factor);
    altScaleLabel->setText(QString("Altitude ×%1").arg(factor, 0, 'f', 1));
  });
  _map->setAltitudeScale(altScaleSlider->value() / 10.0);

  const auto updateViewMode = [this, tiltLabel, tiltSlider, altScaleLabel, altScaleSlider](bool enabled) {
    _map->setViewMode(enabled ? ULogMapWidget::Tilted3D : ULogMapWidget::Flat2D);
    tiltLabel->setEnabled(enabled);
    tiltSlider->setEnabled(enabled);
    altScaleLabel->setEnabled(enabled);
    altScaleSlider->setEnabled(enabled);
  };
  connect(_view3dButton, &QPushButton::toggled, this, updateViewMode);
  connect(_view3dButton, &QPushButton::toggled, this, &ULogReplayPanel::layoutOverlays);
  updateViewMode(false);

  auto* modelSizeSlider = new QSlider(Qt::Horizontal, preferenceFields);
  modelSizeSlider->setRange(14, 90);
  modelSizeSlider->setValue(44);
  preferences->addRow("Vehicle size", modelSizeSlider);
  connect(modelSizeSlider, &QSlider::valueChanged, _map, &ULogMapWidget::setVehicleIconSize);
  _map->setVehicleIconSize(modelSizeSlider->value());

  _showSticksCheck = new QCheckBox("Show RC sticks", preferenceFields);
  _showSticksCheck->setChecked(true);
  preferences->addRow(_showSticksCheck);
  connect(_showSticksCheck, &QCheckBox::toggled, this, &ULogReplayPanel::layoutOverlays);
  _showMessagesCheck = new QCheckBox("Show STATUSTEXT", preferenceFields);
  _showMessagesCheck->setChecked(true);
  preferences->addRow(_showMessagesCheck);
  connect(_showMessagesCheck, &QCheckBox::toggled, this, &ULogReplayPanel::layoutOverlays);
  _showPlotsCheck = new QCheckBox("Show plots", preferenceFields);
  preferences->addRow(_showPlotsCheck);
  connect(_showPlotsCheck, &QCheckBox::toggled, this, &ULogReplayPanel::plotAreaRequested);

  _summaryLabel = new QLabel(preferenceFields);
  _summaryLabel->setWordWrap(true);
  preferences->addRow(_summaryLabel);
  _preferences->setWidget(preferenceFields);
  connect(preferencesButton, &QPushButton::toggled, this, [this](bool visible) {
    _preferences->setVisible(visible);
    if (visible)
    {
      _preferences->raise();
      layoutOverlays();
    }
  });

  auto* transportFrame = new QFrame(content);
  transportFrame->setObjectName("replayTransport");
  auto* transport = new QHBoxLayout(transportFrame);
  transport->setContentsMargins(8, 5, 8, 5);
  _playButton = new QPushButton("Play", transportFrame);
  _playButton->setObjectName("replayPlay");
  _playButton->setFixedWidth(ScreenScaling::scaled(70));
  connect(_playButton, &QPushButton::clicked, this, &ULogReplayPanel::onPlayPause);
  transport->addWidget(_playButton);

  _restartButton = new QPushButton("Restart", transportFrame);
  connect(_restartButton, &QPushButton::clicked, this, [this]() { setTime(0.0); });
  transport->addWidget(_restartButton);

  _timeSlider = new QSlider(Qt::Horizontal, transportFrame);
  _timeSlider->setAccessibleName("Replay position");
  _timeSlider->setRange(0, 0);
  connect(_timeSlider, &QSlider::sliderMoved, this, &ULogReplayPanel::onSliderMoved);
  // valueChanged also handles clicks on the groove and keyboard input.
  connect(_timeSlider, &QSlider::valueChanged, this, [this](int value) {
    if (!_timeSlider->isSliderDown())
    {
      onSliderMoved(value);
    }
  });
  transport->addWidget(_timeSlider, 1);

  _timeLabel = new QLabel("0:00.0 / 0:00.0", transportFrame);
  transport->addWidget(_timeLabel);
  _speedCombo = new QComboBox(transportFrame);
  _speedCombo->setAccessibleName("Playback speed");
  _speedCombo->setToolTip("Playback speed");
  for (double speed : kSpeeds)
  {
    _speedCombo->addItem(QString("%1×").arg(speed), speed);
  }
  _speedCombo->setCurrentIndex(kDefaultSpeedIndex);
  _speed = kSpeeds[kDefaultSpeedIndex];
  connect(_speedCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &ULogReplayPanel::onSpeedChanged);
  transport->addWidget(_speedCombo);
  layout->addWidget(transportFrame);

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
  _messageModel->setTrack(_track);
  _rcPanel->setControls(_track ? _track->rcControls() : std::vector<ULogReplayRcControl>{});

  _map->clearTrack(/*resetView=*/true);
  if (_track)
  {
    _map->setTrack(_track->fixes());
  }

  const double duration = _track ? _track->duration() : 0.0;
  {
    const QSignalBlocker blocker(_timeSlider);
    _timeSlider->setRange(0, static_cast<int>(std::min(std::ceil(duration * 1000.0),
                                                     static_cast<double>(std::numeric_limits<int>::max()))));
  }
  _timeSlider->setEnabled(duration > 0.0);
  _playButton->setEnabled(duration > 0.0);
  _restartButton->setEnabled(duration > 0.0);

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
  _summaryLabel->setText(QString("Position  %1\nAttitude  %2\nSticks  %3\nFlight mode  %4")
                              .arg(position)
                              .arg(attitude)
                              .arg(sticks)
                              .arg(mode));
}

void ULogReplayPanel::onPlayPause()
{
  if (!_track || _track->duration() <= 0.0)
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
  const double seconds = _track && valueMs == _timeSlider->maximum() ? _track->duration() : valueMs / 1000.0;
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
  const int maxMs = _timeSlider->maximum();
  _timeSlider->setValue(_time == duration ? maxMs : static_cast<int>(std::min(_time * 1000.0, double(maxMs))));
  _timeLabel->setText(formatTime(_time) + " / " + formatTime(duration));

  refreshState();
  refreshMessages();
  emit timeChanged(_time);
}

void ULogReplayPanel::refreshMessages()
{
  const int previousCount = _messageModel->rowCount();
  const auto* scrollbar = _messageView->verticalScrollBar();
  const bool atBottom = scrollbar->value() == scrollbar->maximum();
  _messageModel->setTime(_time);
  const int count = _messageModel->rowCount();
  _messagePlaceholder->setVisible(count == 0);
  _messageView->setVisible(count > 0);
  if (count < previousCount || (count > previousCount && atBottom))
  {
    _messageView->scrollToBottom();
  }
}

void ULogReplayPanel::refreshState()
{
  const ULogReplayState state = _track ? _track->stateAt(_time) : ULogReplayState{};
  _map->setVehicle(state.lat, state.lon, state.altMeters, state.hasAttitude ? state.yawDeg : 0.0,
                   state.hasPosition);
  _hud->setState(state);
  _status->setState(state);
  _leftStick->setValues(state.stickYaw, state.stickThrottle * 2.0 - 1.0, state.hasSticks);
  _rightStick->setValues(state.stickRoll, state.stickPitch, state.hasSticks);
  if (_track)
  {
    _rcPanel->setValues(_track->rcValuesAt(_time));
  }

  QString notice;
  if (_track && state.gpsFixType >= 0 && state.gpsFixType < 3)
  {
    notice = "No 3D GPS fix";
  }
  else if (_track && _track->hasPosition() && !state.hasPosition)
  {
    notice = "Waiting for recorded position";
  }
  if (_mapNotice->text() != notice)
  {
    _mapNotice->setText(notice);
    layoutOverlays();
  }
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
  const int margin = 9;
  const int width = _map->width();
  const int bottom = _map->height() - 18 - margin;
  _mapTools->move(margin, 42);
  const bool showRcInputs = _track && !_track->rcControls().empty();
  const bool showMessages = _showMessagesCheck->isChecked() && _track && !_track->messages().empty();
  const auto geometry = flightOverlayGeometry(_map, _mapTools, showRcInputs ? _rcPanel : nullptr, showMessages);
  _hud->setGeometry(geometry.hud);
  const bool sticksVisible = _showSticksCheck->isChecked() && _track && _track->hasSticks() && !geometry.leftStick.isEmpty();
  _leftStick->setVisible(sticksVisible);
  _rightStick->setVisible(sticksVisible);
  if (sticksVisible)
  {
    _leftStick->setGeometry(geometry.leftStick);
    _rightStick->setGeometry(geometry.rightStick);
  }
  _rcPanel->setVisible(showRcInputs);
  if (showRcInputs)
  {
    _rcPanel->setGeometry(geometry.rcPanel);
  }

  _mapNotice->adjustSize();
  _mapNotice->move((width - _mapNotice->width()) / 2, margin);
  _mapNotice->setVisible(!_mapNotice->text().isEmpty());

  _messagePanel->setVisible(showMessages);
  if (showMessages)
  {
    const auto* scrollbar = _messageView->verticalScrollBar();
    const bool keepLatestVisible = geometry.messages.size() != _messagePanel->size() &&
                                   scrollbar->value() == scrollbar->maximum();
    _messagePanel->setGeometry(geometry.messages);
    if (keepLatestVisible)
    {
      QTimer::singleShot(0, _messageView, &QListView::scrollToBottom);
    }
  }
  const int preferencesLeft = _mapTools->geometry().right() + margin;
  const int preferencesWidth = std::min(283, width - preferencesLeft - margin);
  const QWidget* fields = _preferences->widget();
  const int preferencesHeight = std::max(fields->sizeHint().height(), fields->heightForWidth(preferencesWidth - 2)) + 6;
  _preferences->setGeometry(preferencesLeft, 42, preferencesWidth,
                            std::min(preferencesHeight, std::max(1, bottom - 42)));
}
