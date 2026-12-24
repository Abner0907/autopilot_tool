#include "vio_health_panel.h"

#include <QGridLayout>
#include <QLabel>
#include <QProgressBar>
#include <QVariant>
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
const QString missing = QStringLiteral("—");
const QString good = "#08765a", warn = "#9b5206", bad = "#b12d37", neutral = "#29425d";

QString number(double x, int precision = 0)
{
  return std::isfinite(x) ? QString::number(x, 'f', precision) : missing;
}

QString yesNo(double x)
{
  return x == 1 ? "Yes" : x == 0 ? "No" : missing;
}

int boundedInt(double value, int max = 65535)
{
  return value >= 0 && value <= max && std::floor(value) == value ? int(value) : -1;
}

QString flagNames(int bits)
{
  // Octopus health_monitor.hpp, bits 0..15.
  static const QStringList labels = {
    "Weak XY", "Weak altitude", "Weak yaw", "Weak velocity", "Pure rotation", "Far scene",
    "Low texture", "Dynamic scene", "Sensor glitch", "Stereo disagreement", "Motion unverified",
    "Invalid covariance", "Recovering", "Yaw mismatch", "Position mismatch", "Velocity mismatch"
  };
  if (bits < 0)
    return missing;
  QStringList names;
  for (int i = 0; i < labels.size(); ++i)
    if (bits & (1 << i))
      names << labels[i];
  return QString("0x%1   %2").arg(bits, 4, 16, QChar('0')).arg(bits ? names.join("  ·  ") : "No flags");
}
} // namespace

void VioHealthPanel::Stream::seek(quint64 target, qint64 maxAge)
{
  age = -1;
  fresh = false;
  if (!series)
    return;
  const auto& times = series->timestamps;
  auto it = std::upper_bound(times.begin(), times.end(), target);
  if (it == times.begin())
    return;
  row = size_t(it - times.begin() - 1);
  age = qint64(target - times[row]);
  fresh = age <= maxAge;
}

double VioHealthPanel::Stream::get(const std::string& name) const
{
  const auto it = fields.find(name);
  if (fresh && it != fields.end() && row < it->second->size())
    return (*it->second)[row];
  return std::numeric_limits<double>::quiet_NaN();
}

QString VioHealthPanel::Stream::status() const
{
  if (!series)
    return "Not loaded";
  if (age < 0)
    return "Waiting";
  return fresh ? number(age / 1000., 1) + " ms" : "STALE";
}

VioHealthPanel::VioHealthPanel(QWidget* parent) : QWidget(parent)
{
  setObjectName("vioHealthPanel");
  setStyleSheet("QWidget#vioHealthPanel {background:#edf2f7; border:1px solid #cdd9e4; border-radius:5px;}"
                "QLabel {color:#455c72; background:transparent;}"
                "QLabel[title=true] {color:#264663; font-weight:bold;}"
                "QProgressBar {background:#d4e0eb; border:0; border-radius:3px;}"
                "QProgressBar::chunk {background:#3878b9; border-radius:3px;}");
  auto* layout = new QGridLayout(this);
  layout->setContentsMargins(11, 8, 11, 8);
  layout->setHorizontalSpacing(15);
  layout->setVerticalSpacing(5);
  auto label = [this](const QString& name) {
    auto* l = new QLabel(this);
    l->setObjectName("vio_" + name);
    l->setTextFormat(Qt::PlainText);
    l->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    l->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    _labels.emplace(name, l);
    return l;
  };
  int col = 0;
  auto section = [&](const QString& title, const QString& key,
                     std::initializer_list<std::pair<QString, QString>> rows) {
    auto* grid = new QGridLayout;
    grid->setHorizontalSpacing(5);
    grid->setVerticalSpacing(4);
    grid->setColumnStretch(1, 1);
    auto* heading = new QLabel(title, this);
    heading->setProperty("title", true);
    grid->addWidget(heading, 0, 0);
    grid->addWidget(label(key), 0, 1);
    int i = 1;
    for (const auto& row : rows)
    {
      grid->addWidget(new QLabel(row.first, this), i, 0);
      grid->addWidget(label(row.second), i++, 1);
    }
    layout->addLayout(grid, 0, col);
    layout->setColumnStretch(col++, 1);
    return grid;
  };
  auto* summary = section("VIO HEALTH", "state", {
    {"Score", "score"}, {"Healthy", "healthy"}, {"Continuity", "continuity"},
    {"Est. / Ctrl", "valid"}, {"Visual age", "visual"}, {"Odom age", "odom"}});
  _score = new QProgressBar(this);
  _score->setTextVisible(false);
  _score->setFixedHeight(7);
  summary->addWidget(_score, 7, 0, 1, 2);
  for (int i = 0; i < 2; ++i)
  {
    const QString p = QString::number(i);
    section("CSI " + QString(i ? "2 / 3" : "0 / 1"), p + "source", {
      {"Matches", p + "matches"}, {"Temporal L / R", p + "temp"}, {"Epipolar", p + "epip"},
      {"Quarantine", p + "quarantine"}, {"Cal. shift", p + "shift"},
      {"Keypoints L / R", p + "kpts"}, {"Sample age", p + "age"}});
  }
  section("FILTER", "stats", {
    {"ESKF", "eskf"}, {"IEKF", "iekf"}, {"FEJ", "fej"}, {"MSCKF accepted", "msckf"},
    {"Clones / landmarks", "map"}, {"NIS / χ² reject", "nis"}, {"Bias guard", "guard"}});
  _flags = label("flags");
  _flags->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  _flags->setWordWrap(true);
  layout->addWidget(_flags, 1, 0, 1, 4);
  auto* cov = label("covariance");
  cov->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
  cov->setWordWrap(true);
  layout->addWidget(cov, 2, 0, 1, 4);
  _labels.at("healthy")->setToolTip("Recorded healthy flag when available. Otherwise derived from "
      "initialization, valid estimate and control, original reference, score ≥ 70, no IMU coast or health flags, and no reported stereo quarantine, calibration shift or tracking loss. "
      "This playback summary is not a flight clearance.");
  for (const QString p : {QString("0"), QString("1")})
  {
    _labels.at(p + "source")->setToolTip("Frame uses the stereo annotation. Stats uses the latest frontend summary.");
    for (const auto* name : {"quarantine", "kpts"})
      _labels.at(p + name)->setToolTip("Frontend summary. See Stats age in the Filter section.");
  }
  _labels.at("stats")->setToolTip("Age of the latest frontend statistics sample at the playhead.");
  _labels.at("covariance")->setToolTip("Position variances are squared recorded 1σ uncertainties. "
      "Off-diagonal entries cannot be reconstructed from pos_std.");
  hide();
}

void VioHealthPanel::setLog(const LogSource* log, quint64 origin)
{
  _origin = origin;
  auto bind = [log](Stream& stream, const std::string& name) {
    stream = {};
    if (!log)
      return;
    const auto it = log->timeseries().find(name);
    if (it == log->timeseries().end())
      return;
    stream.series = &it->second;
    for (const auto& field : it->second.data)
      stream.fields.emplace(field.first, &field.second);
  };
  bind(_odom, "/vio/odom");
  bind(_stats, "/slam/frontend_stats");
  bind(_pairs[0], "/stereo0/annotations");
  bind(_pairs[1], "/stereo1/annotations");
}

void VioHealthPanel::setTime(double seconds)
{
  const auto target = _origin + quint64(qRound64(seconds * 1e6));
  _odom.seek(target, 100000);
  _stats.seek(target, 1500000);
  auto put = [this](const QString& name, const QString& text, const QString& color = neutral) {
    auto* l = _labels.at(name);
    if (l->text() != text)
      l->setText(text);
    if (l->property("ink").toString() != color)
    {
      l->setProperty("ink", color);
      l->setStyleSheet("color:" + color + "; font-weight:600;");
    }
  };
  // Never substitute the slower statistics stream for an odometry outage.
  auto od = [this](const std::string& key, const std::string& alt = {}) {
    if (_odom.series)
      return _odom.get("/" + key);
    return _stats.get("/vio/" + (alt.empty() ? key : alt));
  };
  const int score = boundedInt(od("health_score", "health/score"), 100);
  const int flags = boundedInt(od("health_flags", "health/flags"));
  const int init = boundedInt(od("initialized"), 1);
  const int ctrl = boundedInt(od("control_output_valid"), 1);
  const int est = boundedInt(od("estimation_valid"), 1);
  const int ref = boundedInt(od("position_reference_valid"), 1);
  const bool stale = _odom.series && _odom.age >= 0 && !_odom.fresh;
  QString state = "No odometry", color = neutral;
  if (stale) { state = "STALE"; color = bad; }
  else if (!_odom.fresh) { state = _odom.series ? "Waiting" : "No odometry"; }
  else if (init == 0) { state = "INIT"; color = warn; }
  else if (est == 0) { state = "INVALID"; color = bad; }
  else if (ctrl == 0 && est == 1) { state = "EST ONLY"; color = warn; }
  else if (ctrl == 1 && ref == 0) { state = "LOCAL CTRL"; color = warn; }
  else if (ctrl == 1 && est == 1 && ref == 1 && init == 1)
  {
    state = od("propagated_only") == 1 ? "IMU COAST" : "CTRL VALID";
    color = state == "IMU COAST" ? warn : good;
  }
  else state = "Unknown";
  put("score", score < 0 ? missing : QString::number(score) + " / 100");
  _score->setValue(std::max(score, 0));
  static const QStringList continuity = {"Tracking", "Degraded", "Inertial", "Recovering",
                                          "Velocity restored", "Position restored", "Origin lost", "Local tracking"};
  put("continuity", continuity.value(boundedInt(od("continuity"), 7), missing));
  put("valid", yesNo(est) + " / " + yesNo(ctrl));
  const auto visual = od("measurement_age_s");
  put("visual", visual >= 0 ? number(visual * 1000, 1) + " ms" : missing);
  put("odom", _odom.status(), stale ? bad : neutral);
  put("stats", "Stats " + _stats.status(), _stats.age >= 0 && !_stats.fresh ? warn : neutral);
  QStringList alerts;
  if (_stats.get("/matcher/tracking_valid") == 0)
    alerts << "Tracking lost";
  const auto quarantine = boundedInt(_stats.get("/vio/health/stereo_quarantine_mask"), 3);
  for (int i = 0; i < 2; ++i)
  {
    auto& pair = _pairs[i];
    pair.seek(target, 100000);
    const auto p = QString::number(i);
    const bool frame = std::isfinite(pair.get("/stereo/matches"));
    const auto count = frame ? pair.get("/stereo/matches") :
        _stats.get(i ? "/matcher/stereo1_csi2_csi3" : "/matcher/stereo0_csi0_csi1");
    const bool fallback = !frame && std::isfinite(count);
    put(p + "source", frame ? "Frame" : fallback ? "Stats" : missing, fallback ? warn : neutral);
    put(p + "matches", number(count), count == 0 ? warn : neutral);
    auto lr = [&](const std::string& name) {
      const auto key = "/matcher/" + name + "[";
      return number(_stats.get(key + std::to_string(2 * i) + "]")) + " / " +
             number(_stats.get(key + std::to_string(2 * i + 1) + "]"));
    };
    put(p + "temp", frame ? number(pair.get("/stereo/temporal_left")) + " / " +
                            number(pair.get("/stereo/temporal_right")) : lr("temporal"));
    put(p + "kpts", lr("kpts"));
    const auto epip = frame ? pair.get("/stereo/epip_deg") :
        _stats.get("/matcher/stereo_epip_deg[" + std::to_string(i) + "]");
    put(p + "epip", epip >= 0 ? number(epip, 2) + "°" : missing);
    const bool isolated = quarantine >= 0 && (quarantine & (1 << i));
    put(p + "quarantine", quarantine < 0 ? missing : yesNo(isolated), isolated ? bad : neutral);
    const auto shift = pair.get("/stereo/cal_shift");
    put(p + "shift", yesNo(shift), shift == 1 ? bad : neutral);
    if (isolated || shift == 1)
      alerts << QString("CSI %1 %2").arg(i ? "2/3" : "0/1", isolated ? "quarantined" : "calibration shift");
    put(p + "age", fallback || !pair.series ? _stats.status() : pair.status());
  }
  const QString extra = alerts.isEmpty() ? QString() : "     ·     " + alerts.join("  ·  ");
  put("flags", "Flags   " + flagNames(flags) + extra, flags > 0 || !alerts.isEmpty() ? warn : neutral);
  int healthy = boundedInt(od("healthy", "health/healthy"), 1);
  const bool derived = healthy < 0;
  if (derived && _odom.fresh && init >= 0 && est >= 0 && ctrl >= 0 && ref >= 0 && flags >= 0 && score >= 0)
  {
    if (!init || !est || !ctrl || !ref || score < 70 || flags || od("propagated_only") == 1 || !alerts.isEmpty())
      healthy = 0;
    else if (od("propagated_only") == 0 && (!_stats.series || _stats.fresh))
      healthy = 1;
  }
  if (color == good && (healthy != 1 || !alerts.isEmpty()))
    color = warn;
  put("state", state, color);
  put("healthy", healthy < 0 ? missing : yesNo(healthy) + (derived ? " (derived)" : ""),
      healthy == 1 && alerts.isEmpty() ? good : healthy >= 0 ? warn : neutral);

  for (const std::string name : {"eskf", "iekf", "fej"})
  {
    QString mode = _odom.series || _stats.series ? "Not logged" : "Not loaded";
    for (const auto& key : {"/" + name + "_enabled", "/" + name + "/enabled", "/use_" + name})
    {
      const bool inOdom = _odom.fields.count(key);
      if (!inOdom && !_stats.fields.count("/vio" + key))
        continue;
      const auto enabled = inOdom ? _odom.get(key) : _stats.get("/vio" + key);
      mode = enabled == 1 ? "Enabled" : enabled == 0 ? "Disabled" : missing;
      break;
    }
    put(QString::fromStdString(name), mode);
  }
  put("msckf", number(od("msckf_accepted", "msckf")));
  put("map", number(od("clones")) + " / " + number(od("landmarks")));
  const auto reject = _stats.get("/vio/health/chi2_reject_rate");
  put("nis", number(_stats.get("/vio/health/mean_nis"), 2) + " / " +
      (std::isfinite(reject) ? number(100 * reject, 1) + "%" : missing));
  put("guard", yesNo(_stats.get("/vio/bias_guard_active")));

  QStringList sigma, variance;
  for (int i = 0; i < 3; ++i)
  {
    const auto s = _odom.get("/pos_std[" + std::to_string(i) + "]");
    sigma << (s >= 0 ? number(s, 4) : missing);
    variance << (s >= 0 && std::isfinite(s * s) ? QString::number(s * s, 'g', 4) : missing);
  }
  const bool invalid = flags >= 0 && (flags & (1 << 11));
  put("covariance", QString("Position covariance%1    σ XYZ (m)   %2     ·     Diag XYZ (m², derived)   %3")
      .arg(invalid ? "   INVALID" : "", sigma.join("  /  "), variance.join("  /  ")), invalid ? bad : neutral);
}
