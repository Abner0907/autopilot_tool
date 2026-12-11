#pragma once

#include <QElapsedTimer>
#include <QWidget>

class QCheckBox;
class QFrame;
class QSplitter;
class QComboBox;
class QLabel;
class QListView;
class QPushButton;
class QScrollArea;
class QSlider;
class QTimer;

class ULogReplayHud;
class ULogReplayMessageModel;
class ULogReplayRcPanel;
class ULogReplayStatus;
class ULogMapWidget;
class ULogReplayTrack;
class ULogStickWidget;

// Replay tab: flight instruments and logged telemetry over the moving map,
// with playback controls and optional synchronized plots underneath.
class ULogReplayPanel : public QWidget
{
  Q_OBJECT
public:
  explicit ULogReplayPanel(QWidget* parent = nullptr);

  // The track is owned by the caller and must outlive the panel's use of
  // it; pass nullptr to clear.
  void setTrack(const ULogReplayTrack* track);

  // Shows the viewer's plot area underneath the replay, so the curves can
  // be read at the instant the model is showing. The widget is owned by
  // the caller and is only reparented here; nullptr hands it back.
  void setPlotArea(QWidget* plots);
  bool showsPlots() const;

signals:
  // Current replay position, in seconds since the start of the log - the
  // same axis the plots use.
  void timeChanged(double seconds);
  // The "Show plots" checkbox; the viewer owns the plot area, so it does
  // the moving.
  void plotAreaRequested(bool visible);

protected:
  // Keeps the overlays pinned to the map's corners as it resizes.
  bool eventFilter(QObject* watched, QEvent* event) override;

private slots:
  void onPlayPause();
  void onTick();
  void onSliderMoved(int valueMs);
  void onSpeedChanged(int index);
  void onMapSourceChanged(int index);

private:
  void setPlaying(bool playing);
  void setTime(double seconds);
  void refreshState();
  void refreshMessages();
  void layoutOverlays();
  void updateSummary();

  const ULogReplayTrack* _track = nullptr;

  ULogMapWidget* _map;
  ULogReplayHud* _hud;
  ULogReplayStatus* _status;
  ULogStickWidget* _leftStick;   // throttle / yaw
  ULogStickWidget* _rightStick;  // pitch / roll
  ULogReplayRcPanel* _rcPanel;
  QLabel* _mapNotice;
  QFrame* _mapTools;
  QScrollArea* _preferences;
  QCheckBox* _showSticksCheck;
  QCheckBox* _showMessagesCheck;
  QFrame* _messagePanel;
  QLabel* _messagePlaceholder;
  QListView* _messageView;
  ULogReplayMessageModel* _messageModel;

  QSplitter* _splitter;
  QWidget* _plotArea = nullptr;
  QCheckBox* _showPlotsCheck;

  QComboBox* _mapSourceCombo;
  QPushButton* _view3dButton;
  QLabel* _summaryLabel;

  QPushButton* _playButton;
  QPushButton* _restartButton;
  QSlider* _timeSlider;
  QLabel* _timeLabel;
  QComboBox* _speedCombo;

  // Playback is a one-shot timer that re-arms itself when the frame it
  // produced has actually been painted (see eventFilter), rather than a
  // repeating one. A repeating timer keeps handing out frames whether or
  // not the last one reached the screen, and on a platform where the
  // repaint costs more than the interval - macOS, where the map is drawn
  // at twice the pixels - the ticks pile up, the paint events never get a
  // turn, and the replay lurches between the few frames that do get
  // drawn.
  QTimer* _timer;
  QElapsedTimer _wallClock;
  // Set when a frame's state has been pushed to the widgets and the map
  // has yet to paint it.
  bool _framePending = false;
  // Frame accounting for the optional playback diagnostics - see
  // replayDebugEnabled() in the .cpp.
  int _framesProduced = 0;
  int _framesPainted = 0;
  QElapsedTimer _debugClock;
  double _debugStartTime = 0.0;
  bool _playing = false;
  double _time = 0.0;   // seconds into the log
  double _speed = 1.0;  // playback rate
};
