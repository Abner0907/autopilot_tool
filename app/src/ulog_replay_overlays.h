#pragma once

#include <QString>
#include <QWidget>

#include "ulog_replay_track.h"

class QGridLayout;
class QLabel;
class QScrollArea;
class QToolButton;
class ULogReplayRcPanel;

enum class FlightMapTool { Vehicle, Track, Measure, Coordinates };

struct FlightOverlayGeometry
{
  QRect hud;
  QRect leftStick;
  QRect rightStick;
  QRect rcPanel;
  QRect messages;
};

QString flightViewStyleSheet();
QColor flightMessageColor(char level);
QToolButton* makeFlightMapTool(QWidget* parent, FlightMapTool tool, const QString& text, const QString& hint);
FlightOverlayGeometry flightOverlayGeometry(const ULogMapWidget* map, const QWidget* mapTools,
                                              const ULogReplayRcPanel* rcPanel, bool showMessages);

// Flight instruments over the replay map. The glass lets mouse events
// through so it can sit over the map without blocking pan or zoom.
class ULogReplayHud : public QWidget
{
public:
  explicit ULogReplayHud(QWidget* parent = nullptr);
  void setState(const ULogReplayState& state);

protected:
  void paintEvent(QPaintEvent* event) override;

private:
  ULogReplayState _state;
};

class ULogReplayStatus : public QWidget
{
public:
  explicit ULogReplayStatus(QWidget* parent = nullptr);
  void setState(const ULogReplayState& state);

protected:
  void paintEvent(QPaintEvent* event) override;

private:
  ULogReplayState _state;
};

// Recorded RC inputs displayed as read-only indicators.
class ULogReplayRcPanel : public QWidget
{
public:
  explicit ULogReplayRcPanel(QWidget* parent = nullptr);
  void setControls(const std::vector<ULogReplayRcControl>& controls);
  void setValues(std::vector<ULogReplayRcValue> values);
  int preferredHeight(int width) const;

protected:
  void resizeEvent(QResizeEvent* event) override;

private:
  void positionCards();

  QScrollArea* _scroll;
  QGridLayout* _grid;
  std::vector<ULogReplayRcControl> _controls;
  std::vector<ULogReplayRcValue> _values;
  std::vector<QLabel*> _cards;
  int _columns = 0;
};

// One RC stick: a square gate with a crosshair and the stick position.
//
// Values are -1..1 on both axes; a throttle stick is passed in the same
// range by the caller (2*throttle-1) and drawn with its rest position at
// the bottom rather than the centre.
class ULogStickWidget : public QWidget
{
  Q_OBJECT
public:
  ULogStickWidget(const QString& title, bool verticalSelfCentring, QWidget* parent = nullptr);

  void setValues(double horizontal, double vertical, bool valid);

  QSize sizeHint() const override { return QSize(110, 124); }

protected:
  void paintEvent(QPaintEvent* event) override;

private:
  QString _title;
  bool _verticalSelfCentring = true;
  double _h = 0.0;
  double _v = 0.0;
  bool _valid = false;
};
