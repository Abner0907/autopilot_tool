#include "status_panel.h"

#include <QStringList>

#include <vector>

#include <QFont>
#include <QFontMetrics>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

IndicatorLed::IndicatorLed(QWidget* parent) : QWidget(parent)
{
  setFixedSize(18, 18);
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

  QColor dotColor;
  QColor ringColor;
  switch (_state)
  {
    case State::Green:
      dotColor = QColor(0x12, 0xa1, 0x65);
      ringColor = QColor(0xea, 0xfb, 0xf3);
      break;
    case State::Yellow:
      dotColor = QColor(0xf5, 0x9e, 0x0b);
      ringColor = QColor(0xff, 0xf8, 0xeb);
      break;
    case State::Red:
    default:
      dotColor = QColor(0xe5, 0x18, 0x37);
      ringColor = QColor(0xff, 0xf1, 0xee);
      break;
  }

  const QPointF center(width() / 2.0, height() / 2.0);
  painter.setPen(Qt::NoPen);
  painter.setBrush(ringColor);
  painter.drawEllipse(center, 8.0, 8.0);
  painter.setBrush(dotColor);
  painter.drawEllipse(center, 5.0, 5.0);
}

StatusPanel::StatusPanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  QFont mono("monospace");
  mono.setStyleHint(QFont::TypeWriter);
  mono.setPixelSize(11);

  QFont stdMono("monospace");
  stdMono.setStyleHint(QFont::TypeWriter);
  stdMono.setPixelSize(10);

  auto* outer = new QHBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  outer->setSpacing(10);

  // Left sub-column: Raw sensors (AHRS1 + AHRS2) + Peripherals/Battery
  auto* leftCol = new QVBoxLayout;
  leftCol->setContentsMargins(0, 0, 0, 0);
  leftCol->setSpacing(8);
  outer->addLayout(leftCol, /*stretch=*/7);

  auto* rawHead = new QHBoxLayout;
  rawHead->setContentsMargins(0, 0, 0, 0);
  auto* rawTitle = new QLabel("Raw sensors", this);
  rawTitle->setObjectName("subSectionTitle");
  rawHead->addWidget(rawTitle);
  rawHead->addStretch();
  auto* imuTag = new QLabel("IMU1 / IMU2 Redundancy", this);
  imuTag->setObjectName("dimLabel");
  rawHead->addWidget(imuTag);
  leftCol->addLayout(rawHead);

  // The airframe carries two of each sensor, reported as two AHRS: AHRS1
  // in SCALED_IMU/SCALED_PRESSURE, AHRS2 in SCALED_IMU2/SCALED_PRESSURE2.
  auto* ahrsRow = new QHBoxLayout;
  ahrsRow->setContentsMargins(0, 0, 0, 0);
  ahrsRow->setSpacing(10);
  leftCol->addLayout(ahrsRow);

  const std::array<const char*, MavlinkReceiver::AhrsCount> ahrsTitles = {
    "AHRS1 (SCALED_IMU / SCALED_PRESSURE)", "AHRS2 (SCALED_IMU2 / SCALED_PRESSURE2)"
  };
  const std::array<const char*, MavlinkReceiver::AhrsCount> imuMessageLabels = { "SCALED_IMU received",
                                                                                 "SCALED_IMU2 received" };

  for (int unit = 0; unit < MavlinkReceiver::AhrsCount; ++unit)
  {
    const auto ahrs = static_cast<MavlinkReceiver::Ahrs>(unit);
    auto* ahrsBox = new QFrame(this);
    ahrsBox->setObjectName("subCard");
    auto* ahrsVBox = new QVBoxLayout(ahrsBox);
    ahrsVBox->setContentsMargins(8, 7, 8, 7);
    ahrsVBox->setSpacing(4);
    ahrsRow->addWidget(ahrsBox, /*stretch=*/1);

    auto* ahrsTitle = new QLabel(ahrsTitles[unit], ahrsBox);
    ahrsTitle->setObjectName("subCardHeader");
    ahrsVBox->addWidget(ahrsTitle);

    auto* ahrsGrid = new QGridLayout;
    ahrsGrid->setContentsMargins(0, 0, 0, 0);
    ahrsGrid->setHorizontalSpacing(5);
    ahrsGrid->setVerticalSpacing(3);
    ahrsVBox->addLayout(ahrsGrid);

    int ahrsRowIndex = 0;
    _imuMessageLeds[unit] = new IndicatorLed(ahrsBox);
    ahrsGrid->addWidget(_imuMessageLeds[unit], ahrsRowIndex, 0);
    auto* imuLbl = new QLabel(imuMessageLabels[unit], ahrsBox);
    imuLbl->setStyleSheet("font-size: 11px; font-weight: 600;");
    ahrsGrid->addWidget(imuLbl, ahrsRowIndex, 1, 1, 3);
    ++ahrsRowIndex;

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
      auto* rowLbl = new QLabel(entry.second, ahrsBox);
      rowLbl->setStyleSheet("font-size: 11px; color: #374151;");
      ahrsGrid->addWidget(rowLbl, ahrsRowIndex, 1);

      _groupValueLabels[group] = new QLabel("--", ahrsBox);
      _groupValueLabels[group]->setFont(mono);
      _groupValueLabels[group]->setStyleSheet("font-size: 11px; font-weight: 600;");
      ahrsGrid->addWidget(_groupValueLabels[group], ahrsRowIndex, 2);

      _groupStdLabels[group] = new QLabel("", ahrsBox);
      _groupStdLabels[group]->setFont(stdMono);
      _groupStdLabels[group]->setObjectName("stdChip");
      ahrsGrid->addWidget(_groupStdLabels[group], ahrsRowIndex, 3);
      ++ahrsRowIndex;
    }
    ahrsGrid->setColumnStretch(1, 1);
  }

  // Distance Sensor + Battery Comm + Battery Lock in one recessed sub-card
  auto* periphCard = new QFrame(this);
  periphCard->setObjectName("subCard");
  auto* periphLayout = new QVBoxLayout(periphCard);
  periphLayout->setContentsMargins(12, 8, 12, 8);
  periphLayout->setSpacing(6);
  leftCol->addWidget(periphCard);

  // Row 1: Distance Sensor + value + Distance ON button
  {
    const int group = MavlinkReceiver::DistanceSensor;
    auto* distRow = new QHBoxLayout;
    distRow->setContentsMargins(0, 0, 0, 0);
    distRow->setSpacing(8);
    _groupLeds[group] = new IndicatorLed(periphCard);
    distRow->addWidget(_groupLeds[group]);
    distRow->addWidget(new QLabel("Distance Sensor (current_distance)", periphCard));
    distRow->addStretch();

    _groupValueLabels[group] = new QLabel("--", periphCard);
    _groupValueLabels[group]->setFont(mono);
    _groupValueLabels[group]->setStyleSheet("font-weight: 600;");
    distRow->addWidget(_groupValueLabels[group]);

    _groupStdLabels[group] = new QLabel("", periphCard);
    _groupStdLabels[group]->hide();

    auto* distanceOnButton = new QPushButton("Distance ON", periphCard);
    distanceOnButton->setCursor(Qt::PointingHandCursor);
    distanceOnButton->setEnabled(_receiver->hasVehicle());
    distanceOnButton->setToolTip("Send \"siman_sky test\" over MAVLink shell");
    distRow->addWidget(distanceOnButton);
    connect(distanceOnButton, &QPushButton::clicked, this, [this]() {
      _receiver->sendConsoleCommand("siman_sky test\n");
    });
    connect(_receiver, &MavlinkReceiver::vehicleDiscovered, distanceOnButton, [distanceOnButton]() {
      distanceOnButton->setEnabled(true);
    });
    periphLayout->addLayout(distRow);
  }

  auto* periphDivider = new QFrame(periphCard);
  periphDivider->setObjectName("hairline");
  periphDivider->setFixedHeight(1);
  periphLayout->addWidget(periphDivider);

  // Row 2: Battery Comm + Battery Lock (L/R)
  {
    auto* battRow = new QHBoxLayout;
    battRow->setContentsMargins(0, 0, 0, 0);
    battRow->setSpacing(16);

    // Battery Comm
    const int commGroup = MavlinkReceiver::BatteryComm;
    auto* commBox = new QHBoxLayout;
    commBox->setContentsMargins(0, 0, 0, 0);
    commBox->setSpacing(6);
    _groupLeds[commGroup] = new IndicatorLed(periphCard);
    commBox->addWidget(_groupLeds[commGroup]);
    commBox->addWidget(new QLabel("Battery Comm (id)", periphCard));
    commBox->addStretch();
    _groupValueLabels[commGroup] = new QLabel("--", periphCard);
    _groupValueLabels[commGroup]->setFont(mono);
    _groupValueLabels[commGroup]->setStyleSheet("font-weight: 600;");
    commBox->addWidget(_groupValueLabels[commGroup]);
    _groupStdLabels[commGroup] = new QLabel("", periphCard);
    _groupStdLabels[commGroup]->hide();
    battRow->addLayout(commBox, /*stretch=*/1);

    // Battery Lock L/R
    auto* lockBox = new QHBoxLayout;
    lockBox->setContentsMargins(0, 0, 0, 0);
    lockBox->setSpacing(5);
    _groupLeds[MavlinkReceiver::BatteryLockLeft] = new IndicatorLed(periphCard);
    lockBox->addWidget(_groupLeds[MavlinkReceiver::BatteryLockLeft]);
    auto* lTag = new QLabel("L", periphCard);
    lTag->setStyleSheet("font-weight: 700; font-size: 11px;");
    lockBox->addWidget(lTag);

    _groupLeds[MavlinkReceiver::BatteryLockRight] = new IndicatorLed(periphCard);
    lockBox->addWidget(_groupLeds[MavlinkReceiver::BatteryLockRight]);
    auto* rTag = new QLabel("R", periphCard);
    rTag->setStyleSheet("font-weight: 700; font-size: 11px;");
    lockBox->addWidget(rTag);

    lockBox->addWidget(new QLabel("Battery Lock (fault_bitmask)", periphCard));
    lockBox->addStretch();

    _groupValueLabels[MavlinkReceiver::BatteryLockLeft] = new QLabel("--", periphCard);
    _groupValueLabels[MavlinkReceiver::BatteryLockLeft]->setFont(mono);
    _groupValueLabels[MavlinkReceiver::BatteryLockLeft]->setStyleSheet("font-weight: 600;");
    lockBox->addWidget(_groupValueLabels[MavlinkReceiver::BatteryLockLeft]);

    _groupStdLabels[MavlinkReceiver::BatteryLockLeft] = new QLabel("", periphCard);
    _groupStdLabels[MavlinkReceiver::BatteryLockLeft]->hide();

    _groupValueLabels[MavlinkReceiver::BatteryLockRight] = new QLabel(periphCard);
    _groupValueLabels[MavlinkReceiver::BatteryLockRight]->hide();
    _groupStdLabels[MavlinkReceiver::BatteryLockRight] = new QLabel(periphCard);
    _groupStdLabels[MavlinkReceiver::BatteryLockRight]->hide();

    battRow->addLayout(lockBox, /*stretch=*/1);
    periphLayout->addLayout(battRow);
  }

  // Right sub-column: Dual GPS (Left GPS2_RAW & Right GPS_RAW_INT)
  auto* gpsCol = new QVBoxLayout;
  gpsCol->setContentsMargins(0, 0, 0, 0);
  gpsCol->setSpacing(8);
  outer->addLayout(gpsCol, /*stretch=*/5);

  auto* gpsHead = new QHBoxLayout;
  gpsHead->setContentsMargins(0, 0, 0, 0);
  auto* gpsTitle = new QLabel("GPS", this);
  gpsTitle->setObjectName("subSectionTitle");
  gpsHead->addWidget(gpsTitle);
  gpsHead->addStretch();
  auto* rtkTag = new QLabel("Dual-Antenna RTK", this);
  rtkTag->setObjectName("dimLabel");
  gpsHead->addWidget(rtkTag);
  gpsCol->addLayout(gpsHead);

  using GpsRow = std::pair<MavlinkReceiver::Group, const char*>;
  const std::vector<std::pair<const char*, std::vector<GpsRow>>> gpsSections = {
    { "Left (GPS2_RAW)",
      { { MavlinkReceiver::GpsLeft, "Module" },
        { MavlinkReceiver::GpsRtcm, "RTCM (MSM7 valid)" },
        { MavlinkReceiver::Pps, "PPS (event flags bit 2)" } } },
    { "Right (GPS_RAW_INT)",
      { { MavlinkReceiver::GpsRight, "Module" },
        { MavlinkReceiver::GpsHeading, "Heading (yaw x0.01)" } } },
  };

  for (const auto& section : gpsSections)
  {
    auto* sectionBox = new QFrame(this);
    sectionBox->setObjectName("subCard");
    auto* secVBox = new QVBoxLayout(sectionBox);
    secVBox->setContentsMargins(8, 7, 8, 7);
    secVBox->setSpacing(4);
    gpsCol->addWidget(sectionBox, /*stretch=*/1);

    auto* secTitle = new QLabel(section.first, sectionBox);
    secTitle->setObjectName("subCardHeader");
    secVBox->addWidget(secTitle);

    auto* sectionGrid = new QGridLayout;
    sectionGrid->setContentsMargins(0, 0, 0, 0);
    sectionGrid->setHorizontalSpacing(5);
    sectionGrid->setVerticalSpacing(4);
    secVBox->addLayout(sectionGrid);

    int sectionRow = 0;
    for (const GpsRow& entry : section.second)
    {
      const int group = entry.first;
      _groupLeds[group] = new IndicatorLed(sectionBox);
      sectionGrid->addWidget(_groupLeds[group], sectionRow, 0);
      auto* rowLbl = new QLabel(entry.second, sectionBox);
      rowLbl->setStyleSheet("font-size: 11px; color: #374151;");
      sectionGrid->addWidget(rowLbl, sectionRow, 1);

      _groupValueLabels[group] = new QLabel("--", sectionBox);
      _groupValueLabels[group]->setFont(mono);
      _groupValueLabels[group]->setStyleSheet("font-size: 11px; font-weight: 600;");
      _groupValueLabels[group]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

      _groupStdLabels[group] = new QLabel("", sectionBox);
      _groupStdLabels[group]->setFont(stdMono);
      _groupStdLabels[group]->setObjectName("stdChip");
      _groupStdLabels[group]->hide();

      if (group == MavlinkReceiver::GpsLeft || group == MavlinkReceiver::GpsRight ||
          group == MavlinkReceiver::GpsHeading)
      {
        sectionGrid->addWidget(_groupValueLabels[group], sectionRow, 2, 1, 2);
      }
      else
      {
        sectionGrid->addWidget(_groupValueLabels[group], sectionRow, 2);
        sectionGrid->addWidget(_groupStdLabels[group], sectionRow, 3);
      }
      ++sectionRow;
    }
    sectionGrid->setColumnStretch(1, 1);
  }

  reserveValueColumnWidths();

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

// Every value/std label is given the width of the widest thing it can ever
// show, up front. Without this each box is exactly as wide as its current
// text, so a value going from "9.812" to "10.034" - or a std appearing
// where there was none - resized the AHRS1 box, shoved AHRS2 and the GPS
// box sideways, and, since any change in the content's size hint makes
// ScreenScaling refit the whole window, could rescale everything else
// with it. Several times a second, at telemetry rates.
//
// A minimum rather than a fixed width: a value wider than its sample (an
// eph in the hundreds of metres, say) still shows in full, it just costs
// one jump when it first appears instead of clipping.
void StatusPanel::reserveValueColumnWidths()
{
  const auto hasStdHistory = [](MavlinkReceiver::Group group) {
    for (int unit = 0; unit < MavlinkReceiver::AhrsCount; ++unit)
    {
      const auto ahrs = static_cast<MavlinkReceiver::Ahrs>(unit);
      if (group == MavlinkReceiver::accelGroup(ahrs) || group == MavlinkReceiver::gyroGroup(ahrs) ||
          group == MavlinkReceiver::magGroup(ahrs) || group == MavlinkReceiver::pressureAltGroup(ahrs))
      {
        return true;
      }
    }
    return false;
  };

  const auto reserve = [](QLabel* label, std::initializer_list<const char*> samples, int extraPadding = 0) {
    const QFontMetrics metrics = label->fontMetrics();
    int width = 0;
    for (const char* sample : samples)
    {
      width = qMax(width, metrics.horizontalAdvance(QLatin1String(sample)));
    }
    label->setMinimumWidth(width + extraPadding);
  };

  for (int i = 0; i < MavlinkReceiver::GroupCount; ++i)
  {
    QLabel* value = _groupValueLabels[i];
    QLabel* std = _groupStdLabels[i];
    switch (static_cast<MavlinkReceiver::Group>(i))
    {
      case MavlinkReceiver::GpsLeft:
      case MavlinkReceiver::GpsRight:
        reserve(value, { "3D fix, 16 sats, eph 0.85" }, 4);
        break;
      case MavlinkReceiver::GpsHeading:
        reserve(value, { "000.0 deg", "no heading" }, 4);
        break;
      case MavlinkReceiver::GpsRtcm:
        reserve(value, { "MSM7 valid", "no MSM7" }, 4);
        break;
      case MavlinkReceiver::Pps:
        reserve(value, { "pulse ok", "no pulse" }, 4);
        break;
      default:
        // Plain numbers, printed 'f', 3. Right-aligned so the decimal
        // points line up down the column and a sign appearing does not
        // nudge the digits after it.
        reserve(value, { "-000.000" }, 4);
        value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        // Only the AHRS rows keep a history to take a std of (see
        // MavlinkReceiver::pushHistorySample); elsewhere the label stays
        // empty and reserving room for it would just be padding.
        if (hasStdHistory(static_cast<MavlinkReceiver::Group>(i)))
        {
          reserve(std, { "std 0.000" }, 14);
        }
        break;
    }
  }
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
      _groupStdLabels[i]->show();
    }
    else if (group == MavlinkReceiver::GpsRtcm || group == MavlinkReceiver::Pps)
    {
      _groupStdLabels[i]->clear();
      _groupStdLabels[i]->hide();
    }
    else
    {
      _groupStdLabels[i]->setText(hasStd ? QString("std %1").arg(std, 0, 'f', 3) : "");
    }
  }
}
