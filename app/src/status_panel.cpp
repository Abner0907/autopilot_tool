#include "status_panel.h"

#include <QStringList>

#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPainter>
#include <QTimer>
#include <QHBoxLayout>

IndicatorLed::IndicatorLed(QWidget* parent) : QWidget(parent)
{
  setFixedSize(20, 20);
}

void IndicatorLed::setState(State state)
{
  if (_state != state)
  {
    _state = state;
    update();
  }
}

void IndicatorLed::paintEvent(QPaintEvent*)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.setPen(QPen(Qt::black, 1));

  QColor color;
  switch (_state)
  {
    case State::Green:
      color = QColor(0x2e, 0xb8, 0x2e);
      break;
    case State::Yellow:
      color = QColor(0xe6, 0xc2, 0x00);
      break;
    case State::Red:
    default:
      color = QColor(0xc9, 0x2b, 0x2b);
      break;
  }
  painter.setBrush(color);
  painter.drawEllipse(rect().adjusted(1, 1, -1, -1));
}

StatusPanel::StatusPanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  // Two boxes rather than one long list: the rows fed by the vehicle's own
  // sensor stream and the rows fed by the GPS receivers answer different
  // questions, and reading either one meant picking its rows out of the
  // other's. Side by side rather than stacked - the panel sits in a column
  // beside the rest of the main window, where height is what is scarce.
  auto* outer = new QHBoxLayout(this);
  // Both boxes hang from the top, so the shorter one does not stretch its
  // rows out to match the taller one.
  outer->setAlignment(Qt::AlignTop);

  auto* sensorBox = new QGroupBox("Raw sensors", this);
  auto* sensorLayout = new QVBoxLayout(sensorBox);
  outer->addWidget(sensorBox, /*stretch=*/0, Qt::AlignTop);

  // The airframe carries two of each sensor, reported as two AHRS: AHRS1
  // in SCALED_IMU/SCALED_PRESSURE, AHRS2 in SCALED_IMU2/SCALED_PRESSURE2.
  // They are drawn side by side because the useful question about two of
  // anything is whether they agree.
  auto* ahrsRow = new QHBoxLayout;
  sensorLayout->addLayout(ahrsRow);

  const std::array<const char*, MavlinkReceiver::AhrsCount> ahrsTitles = {
    "AHRS1 (SCALED_IMU / SCALED_PRESSURE)", "AHRS2 (SCALED_IMU2 / SCALED_PRESSURE2)"
  };
  const std::array<const char*, MavlinkReceiver::AhrsCount> imuMessageLabels = { "SCALED_IMU received",
                                                                                 "SCALED_IMU2 received" };

  for (int unit = 0; unit < MavlinkReceiver::AhrsCount; ++unit)
  {
    const auto ahrs = static_cast<MavlinkReceiver::Ahrs>(unit);
    auto* ahrsBox = new QGroupBox(ahrsTitles[unit], sensorBox);
    auto* ahrsGrid = new QGridLayout(ahrsBox);
    ahrsRow->addWidget(ahrsBox, /*stretch=*/0, Qt::AlignTop);

    int ahrsRowIndex = 0;
    _imuMessageLeds[unit] = new IndicatorLed(ahrsBox);
    ahrsGrid->addWidget(_imuMessageLeds[unit], ahrsRowIndex, 0);
    ahrsGrid->addWidget(new QLabel(imuMessageLabels[unit], ahrsBox), ahrsRowIndex, 1);
    ++ahrsRowIndex;

    // The quantities are the norms of the three axes, in the units the
    // panel has always shown - the wire's milli-g/mrad/mgauss are
    // converted in MavlinkReceiver::handleScaledImu().
    const std::array<std::pair<MavlinkReceiver::Group, const char*>, 4> rows = { {
        { MavlinkReceiver::accelGroup(ahrs), "Accel (m/s2)" },
        { MavlinkReceiver::gyroGroup(ahrs), "Gyro (rad/s)" },
        { MavlinkReceiver::magGroup(ahrs), "Mag (gauss)" },
        { MavlinkReceiver::pressureAltGroup(ahrs), "Pressure Alt (m)" },
    } };
    for (const auto& entry : rows)
    {
      const int group = entry.first;
      _groupLeds[group] = new IndicatorLed(ahrsBox);
      ahrsGrid->addWidget(_groupLeds[group], ahrsRowIndex, 0);
      ahrsGrid->addWidget(new QLabel(entry.second, ahrsBox), ahrsRowIndex, 1);

      _groupValueLabels[group] = new QLabel("--", ahrsBox);
      ahrsGrid->addWidget(_groupValueLabels[group], ahrsRowIndex, 2);

      _groupStdLabels[group] = new QLabel("", ahrsBox);
      ahrsGrid->addWidget(_groupStdLabels[group], ahrsRowIndex, 3);
      ++ahrsRowIndex;
    }
  }

  // Everything else the vehicle reports about itself, under the two units.
  QGridLayout* layout = new QGridLayout;
  sensorLayout->addLayout(layout);

  int row = 0;
  for (const auto& entry : { std::make_pair(MavlinkReceiver::DistanceSensor, "Distance Sensor (current_distance)"),
                              std::make_pair(MavlinkReceiver::BatteryComm, "Battery Comm (id)") })
  {
    const int group = entry.first;
    _groupLeds[group] = new IndicatorLed(sensorBox);
    layout->addWidget(_groupLeds[group], row, 0);
    layout->addWidget(new QLabel(entry.second, sensorBox), row, 1);

    _groupValueLabels[group] = new QLabel("--", sensorBox);
    layout->addWidget(_groupValueLabels[group], row, 2);

    _groupStdLabels[group] = new QLabel("", sensorBox);
    layout->addWidget(_groupStdLabels[group], row, 3);
    ++row;
  }

  // Left/right locks share one line rather than a row each: fault_bitmask
  // is a single value covering both, so seeing them side by side (with an
  // "L"/"R" tag on each LED) reads more naturally than two near-identical
  // rows.
  {
    auto* lockLeds = new QWidget(sensorBox);
    auto* lockLedsLayout = new QHBoxLayout(lockLeds);
    lockLedsLayout->setContentsMargins(0, 0, 0, 0);
    lockLedsLayout->setSpacing(4);

    _groupLeds[MavlinkReceiver::BatteryLockLeft] = new IndicatorLed(lockLeds);
    lockLedsLayout->addWidget(_groupLeds[MavlinkReceiver::BatteryLockLeft]);
    lockLedsLayout->addWidget(new QLabel("L", lockLeds));

    _groupLeds[MavlinkReceiver::BatteryLockRight] = new IndicatorLed(lockLeds);
    lockLedsLayout->addWidget(_groupLeds[MavlinkReceiver::BatteryLockRight]);
    lockLedsLayout->addWidget(new QLabel("R", lockLeds));

    layout->addWidget(lockLeds, row, 0);
    layout->addWidget(new QLabel("Battery Lock (fault_bitmask)", sensorBox), row, 1);

    _groupValueLabels[MavlinkReceiver::BatteryLockLeft] = new QLabel("--", sensorBox);
    layout->addWidget(_groupValueLabels[MavlinkReceiver::BatteryLockLeft], row, 2);

    _groupStdLabels[MavlinkReceiver::BatteryLockLeft] = new QLabel("", sensorBox);
    layout->addWidget(_groupStdLabels[MavlinkReceiver::BatteryLockLeft], row, 3);

    // BatteryLockRight's value/std labels are still updated by refresh()
    // (it loops over every Group uniformly) but aren't placed in the grid -
    // the left label above already shows fault_bitmask, and both groups
    // always carry the same raw value (see handleBatteryStatus()). Left
    // unparented-from-layout, Qt would otherwise float them at (0,0) inside
    // this widget, overlapping the rows above - so keep them hidden.
    _groupValueLabels[MavlinkReceiver::BatteryLockRight] = new QLabel(sensorBox);
    _groupValueLabels[MavlinkReceiver::BatteryLockRight]->hide();
    _groupStdLabels[MavlinkReceiver::BatteryLockRight] = new QLabel(sensorBox);
    _groupStdLabels[MavlinkReceiver::BatteryLockRight]->hide();

    ++row;
  }

  auto* gpsBox = new QGroupBox("GPS", this);
  layout = new QGridLayout(gpsBox);
  outer->addWidget(gpsBox, /*stretch=*/0, Qt::AlignTop);
  row = 0;

  // The two GPS modules, one row each: left is the second receiver
  // (GPS2_RAW), right the first (GPS_RAW_INT). Green needs a 3D fix, an
  // HDOP under 1.0 and more than 15 satellites all at once - see
  // MavlinkReceiver::handleGpsRaw() - and the row spells out which of the
  // three is missing rather than just going red.
  for (const auto& gps : { std::make_pair(MavlinkReceiver::GpsLeft, "Left (GPS2_RAW)"),
                            std::make_pair(MavlinkReceiver::GpsRight, "Right (GPS_RAW_INT)") })
  {
    _groupLeds[gps.first] = new IndicatorLed(gpsBox);
    layout->addWidget(_groupLeds[gps.first], row, 0);
    layout->addWidget(new QLabel(gps.second, gpsBox), row, 1);

    _groupValueLabels[gps.first] = new QLabel("--", gpsBox);
    layout->addWidget(_groupValueLabels[gps.first], row, 2);

    _groupStdLabels[gps.first] = new QLabel("", gpsBox);
    layout->addWidget(_groupStdLabels[gps.first], row, 3);
    ++row;
  }

  // The heading the first receiver reports (its yaw field, centidegrees).
  // A GPS that does not do yaw sends 0, which is why 0 is red rather than
  // "pointing north".
  {
    _groupLeds[MavlinkReceiver::GpsHeading] = new IndicatorLed(gpsBox);
    layout->addWidget(_groupLeds[MavlinkReceiver::GpsHeading], row, 0);
    layout->addWidget(new QLabel("Heading (GPS_RAW_INT yaw)", gpsBox), row, 1);
    _groupValueLabels[MavlinkReceiver::GpsHeading] = new QLabel("--", gpsBox);
    layout->addWidget(_groupValueLabels[MavlinkReceiver::GpsHeading], row, 2);
    _groupStdLabels[MavlinkReceiver::GpsHeading] = new QLabel("", gpsBox);
    layout->addWidget(_groupStdLabels[MavlinkReceiver::GpsHeading], row, 3);
    ++row;
  }

  // RTCM corrections and the PPS line, both read out of
  // CURRENT_EVENT_SEQUENCE's flag bits.
  for (const auto& flag : { std::make_pair(MavlinkReceiver::GpsRtcm, "RTCM (MSM7 valid)"),
                            std::make_pair(MavlinkReceiver::Pps, "PPS (event flags bit 2)") })
  {
    _groupLeds[flag.first] = new IndicatorLed(gpsBox);
    layout->addWidget(_groupLeds[flag.first], row, 0);
    layout->addWidget(new QLabel(flag.second, gpsBox), row, 1);

    _groupValueLabels[flag.first] = new QLabel("--", gpsBox);
    layout->addWidget(_groupValueLabels[flag.first], row, 2);

    _groupStdLabels[flag.first] = new QLabel("", gpsBox);
    layout->addWidget(_groupStdLabels[flag.first], row, 3);
    ++row;
  }

  outer->addStretch();

  connect(_receiver, &MavlinkReceiver::scaledImuUpdated, this, &StatusPanel::onImuMessage);
  connect(_receiver, &MavlinkReceiver::scaledPressureUpdated, this, [this](int) { refresh(); });
  connect(_receiver, &MavlinkReceiver::distanceSensorUpdated, this, &StatusPanel::refresh);
  connect(_receiver, &MavlinkReceiver::batteryStatusUpdated, this, &StatusPanel::refresh);
  connect(_receiver, &MavlinkReceiver::gpsRawUpdated, this, &StatusPanel::refresh);
  connect(_receiver, &MavlinkReceiver::eventSequenceUpdated, this, &StatusPanel::refresh);

  auto* timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &StatusPanel::refresh);
  timer->start(200);
}

void StatusPanel::onImuMessage(int ahrs)
{
  if (ahrs < 0 || ahrs >= MavlinkReceiver::AhrsCount)
  {
    return;
  }
  _lastImuMessageTimer[ahrs].start();
  _everReceivedImu[ahrs] = true;
  refresh();
}

qint64 StatusPanel::staleAfterMs(MavlinkReceiver::Group group)
{
  switch (group)
  {
    // Everything fed by BATTERY_STATUS, which is the slow one.
    case MavlinkReceiver::BatteryComm:
    case MavlinkReceiver::BatteryLockLeft:
    case MavlinkReceiver::BatteryLockRight:
    // The GPS messages and the event sequence are streamed at a few Hz at
    // most, and the same reasoning applies: a window shorter than the gap
    // between messages blinks instead of reporting.
    case MavlinkReceiver::GpsLeft:
    case MavlinkReceiver::GpsRight:
    case MavlinkReceiver::GpsHeading:
    case MavlinkReceiver::GpsRtcm:
    case MavlinkReceiver::Pps:
      return kSlowMessageStaleAfterMs;
    default:
      return kStaleAfterMs;
  }
}

// What a GPS row shows beside its LED: the three figures the module is
// judged on, so a red row says which of them is the problem.
QString StatusPanel::gpsSummary(MavlinkReceiver::Group group) const
{
  const MavlinkReceiver::GpsInfo& gps = _receiver->gpsInfo(group);
  if (!gps.received)
  {
    return "--";
  }

  // GPS_FIX_TYPE, named rather than numbered - with RTCM corrections in
  // the picture, "RTK fixed" against "3D fix" is the difference between
  // centimetres and metres.
  QString fix;
  switch (gps.fixType)
  {
    case 2: fix = "2D fix"; break;
    case 3: fix = "3D fix"; break;
    case 4: fix = "DGPS"; break;
    case 5: fix = "RTK float"; break;
    case 6: fix = "RTK fixed"; break;
    case 7: fix = "static"; break;
    case 8: fix = "PPP"; break;
    default: fix = "no fix"; break;
  }
  const QString sats =
      gps.satellites == 255 ? QString("sats ?") : QString("%1 sats").arg(gps.satellites);
  const QString eph = gps.hasEph ? QString("eph %1").arg(gps.eph, 0, 'f', 2) : QString("eph ?");
  return QString("%1, %2, %3").arg(fix, sats, eph);
}

void StatusPanel::refresh()
{
  for (int unit = 0; unit < MavlinkReceiver::AhrsCount; ++unit)
  {
    const bool imuFresh = _everReceivedImu[unit] && _lastImuMessageTimer[unit].elapsed() <= kStaleAfterMs;
    _imuMessageLeds[unit]->setState(imuFresh ? IndicatorLed::State::Green : IndicatorLed::State::Red);
  }

  for (int i = 0; i < MavlinkReceiver::GroupCount; ++i)
  {
    const auto group = static_cast<MavlinkReceiver::Group>(i);
    const qint64 ms = _receiver->msSinceLastChange(group);
    const bool fresh = ms >= 0 && ms <= staleAfterMs(group);

    const bool hasStd = _receiver->hasStdValue(group);
    const double std = _receiver->stdValue(group);
    const bool unstable = hasStd && std > kStdWarningThreshold;

    IndicatorLed::State state = IndicatorLed::State::Red;
    if (fresh)
    {
      state = unstable ? IndicatorLed::State::Yellow : IndicatorLed::State::Green;
    }
    _groupLeds[i]->setState(state);

    // The GPS and event rows say what they are reporting rather than
    // showing the group's single raw number, which for them is only part
    // of the answer.
    switch (group)
    {
      case MavlinkReceiver::GpsLeft:
      case MavlinkReceiver::GpsRight:
        _groupValueLabels[i]->setText(gpsSummary(group));
        break;
      case MavlinkReceiver::GpsHeading:
      {
        const MavlinkReceiver::GpsInfo& gps = _receiver->gpsInfo(MavlinkReceiver::GpsRight);
        // The heading is the wire's centidegrees times 0.01, and it is the
        // last real one - a zero or two in between does not blank it (see
        // kGpsHeadingZeroGraceMs). No heading at all is said in words,
        // since "0.00 deg" reads like north.
        _groupValueLabels[i]->setText(
            _receiver->hasGpsHeading() ? QString("%1 deg").arg(_receiver->gpsHeadingDeg(), 0, 'f', 2)
                                        : (gps.received ? QString("no heading") : QString("--")));
        break;
      }
      case MavlinkReceiver::GpsRtcm:
      {
        // Bit 0 and bit 1 each report MSM7 valid, one per receiver, and
        // either is enough for the row to be green - but which one it is
        // is worth seeing, since losing one of the two is the state that
        // precedes losing both.
        const quint8 flags = _receiver->eventSequenceFlags();
        QStringList valid;
        if (flags & 0x01)
        {
          valid << "bit 0";
        }
        if (flags & 0x02)
        {
          valid << "bit 1";
        }
        _groupValueLabels[i]->setText(
            !_receiver->hasEventSequence()
                ? QString("--")
                : (valid.isEmpty() ? QString("no MSM7") : QString("MSM7 valid (%1)").arg(valid.join(", "))));
        break;
      }
      case MavlinkReceiver::Pps:
        _groupValueLabels[i]->setText(!_receiver->hasEventSequence()
                                           ? QString("--")
                                           : (_receiver->ppsWorking() ? QString("pulse present")
                                                                      : QString("no pulse")));
        break;
      default:
        _groupValueLabels[i]->setText(_receiver->hasDisplayValue(group)
                                           ? QString::number(_receiver->displayValue(group), 'f', 3)
                                           : "--");
        break;
    }

    // The event flags are a bitset, and seeing it is what makes a
    // disagreement between the two rows explainable.
    if ((group == MavlinkReceiver::GpsRtcm || group == MavlinkReceiver::Pps) && _receiver->hasEventSequence())
    {
      _groupStdLabels[i]->setText(
          QString("flags 0b%1").arg(_receiver->eventSequenceFlags(), 3, 2, QLatin1Char('0')));
    }
    else
    {
      _groupStdLabels[i]->setText(hasStd ? QString("std %1").arg(std, 0, 'f', 3) : "");
    }
  }
}
