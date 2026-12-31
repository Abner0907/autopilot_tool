#include "ulog_viewer_window.h"
#include "vio_replay.h"
#include "mcap_camera_panel.h"
#include "ulog_plot_grid.h"
#include "ulog_plot_tabs.h"

#include <QApplication>
#include <QCheckBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QStandardPaths>
#include <QTabWidget>
#include <QToolButton>
#include <QSet>
#include <algorithm>
#include <cmath>
#include <numeric>

namespace
{
const char engineKey[] = "VioReplay/executable";

QString backend()
{
  const auto selected = QSettings("Athena", "Athena").value(engineKey).toString();
  for (const auto& path : {selected, qEnvironmentVariable("ATHENA_VIO_REPLAY"),
                           QString::fromUtf8(ATHENA_DEFAULT_REPLAY)})
    if (QFileInfo(path).isAbsolute() && QFileInfo(path).isExecutable() && QFileInfo(path).isFile())
      return path;
  const auto bundled = QStandardPaths::findExecutable("octopus_vio_replay", {QCoreApplication::applicationDirPath()});
  return bundled.isEmpty() ? QStandardPaths::findExecutable("octopus_vio_replay") : bundled;
}

QString chooseBackend(QWidget* parent)
{
  const auto path = QFileDialog::getOpenFileName(parent, "Choose octopus_vio_replay executable", backend());
  if (path.isEmpty())
    return {};
  if (!QFileInfo(path).isExecutable())
  {
    QMessageBox::warning(parent, "VIO Replay", "Choose an executable backend.");
    return {};
  }
  QSettings("Athena", "Athena").setValue(engineKey, path);
  return path;
}

QJsonObject split(const QString& direction, const QJsonArray& children)
{
  if (children.size() == 1)
    return children.first().toObject();
  QJsonArray sizes;
  for (int i = 0; i < children.size(); ++i)
    sizes.append(400);
  return {{"type", "splitter"}, {"orientation", direction}, {"sizes", sizes}, {"children", children}};
}

using Layouts = std::vector<std::pair<QString, QJsonObject>>;

Layouts comparisonLayouts(const QString& name, const LogSource::Timeseries& ts)
{
  QSet<QString> available;
  for (const auto& column : ts.data)
    available.insert(QString::fromStdString(column.first));

  // Omit unavailable diagnostics in legacy recordings rather than drawing a
  // flat zero trace. Use the same order and colours throughout every page.
  auto plot = [&](const QStringList& fields) {
    QJsonArray curves;
    for (const auto& field : fields)
      if (available.contains(field))
        curves.append(QJsonObject{{"name", name + field}});
    return QJsonObject{{"type", "plot"}, {"curves", curves}};
  };
  auto column = [&](const QStringList& fields, bool delta = false) {
    QJsonArray plots;
    for (const auto& field : fields)
    {
      const auto pane = delta ? plot({"/Delta/" + field})
                              : plot({"/Recorded/" + field, "/Replay/" + field});
      if (pane["curves"].toArray().size() == (delta ? 1 : 2))
        plots.append(pane);
    }
    return plots;
  };
  Layouts pages;
  auto page = [&](const QString& title, const QJsonArray& left, const QJsonArray& right) {
    QJsonArray columns;
    if (!left.isEmpty())
      columns.append(split("vertical", left));
    if (!right.isEmpty())
      columns.append(split("vertical", right));
    if (!columns.isEmpty())
      pages.emplace_back(title, split("horizontal", columns));
  };
  page("Motion", column({"x_m", "y_m", "z_m"}), column({"vx_mps", "vy_mps", "vz_mps"}));
  const QStringList angles{"roll_deg", "pitch_deg", "yaw_deg"};
  page("Attitude", column(angles), column(angles, true));
  page("IMU bias", column({"gyro_bias_x_radps", "gyro_bias_y_radps", "gyro_bias_z_radps"}),
                   column({"accel_bias_x_mps2", "accel_bias_y_mps2", "accel_bias_z_mps2"}));
  page("Filter", column({"health", "MSCKF", "landmarks"}), column({"sigma_x_m", "sigma_y_m", "sigma_z_m"}));

  // addTab selects the new page, so the overview opens last.
  QJsonArray paths;
  for (const auto& role : {"/Recorded", "/Replay"})
    paths.append(QJsonObject{{"x", name + role + "/x_m"}, {"y", name + role + "/y_m"}});
  const QJsonObject xy{{"type", "plot"}, {"xy", true}, {"curves", paths}};
  page("Compare", {xy}, {plot({"/Delta/xy_m", "/Delta/z_m"}), plot({"/Delta/velocity_mps"}),
                         plot({"/Delta/yaw_deg"})});
  return pages;
}

struct ComparisonStats
{
  QString text;
  QString peak;
  double peakTime = 0;
};

ComparisonStats statistics(const QString& name, const LogSource::Timeseries& ts, const QJsonObject& report,
                           double origin)
{
  ComparisonStats stats;
  QStringList header{QString("%1   ·   %2 / %3 matched").arg(name).arg(ts.timestamps.size())
                         .arg(report["frames_init"].toInt())};
  if (report["update_rate"].isDouble())
    header << QString("Replay updates %1%").arg(100 * report["update_rate"].toDouble(), 0, 'f', 2);
  if (report["filter_ms_p95"].isDouble())
    header << QString("Filter P95 %1 ms").arg(report["filter_ms_p95"].toDouble(), 0, 'f', 2);

  QStringList rms;
  for (const auto& [field, values] : ts.data)
  {
    if (field != "/Delta/xy_m" && field != "/Delta/z_m" &&
        field != "/Delta/velocity_mps" && field != "/Delta/yaw_deg")
      continue;
    const double sum = std::inner_product(values.begin(), values.end(), values.begin(), 0.);
    const QString value = QString::number(std::sqrt(sum / values.size()), 'f', 3);
    if (field == "/Delta/xy_m")
    {
      const auto peak = std::max_element(values.begin(), values.end());
      stats.peakTime = (ts.timestamps[size_t(peak - values.begin())] - origin) / 1e6;
      stats.peak = QString("Peak XY  %1 m   →   %2 s").arg(*peak, 0, 'f', 2).arg(stats.peakTime, 0, 'f', 2);
      rms << "XY " + value + " m";
      header << QString("Final XY Δ %1 m").arg(values.back(), 0, 'f', 2);
    }
    else if (field == "/Delta/z_m")
      rms << "Z " + value + " m";
    else if (field == "/Delta/velocity_mps")
      rms << "Velocity " + value + " m/s";
    else
      rms << "Yaw " + value + "°";
  }
  stats.text = header.join("    ·    ") + "\nRMS difference     " + rms.join("     ·     ");
  return stats;
}
} // namespace

void ULogViewerWindow::setupVioReplay(QHBoxLayout* top, QVBoxLayout* plots)
{
  _vioRun = new QToolButton(this);
  _vioRun->setObjectName("vioReplay");
  _vioRun->setText("VIO Replay");
  _vioRun->setToolTip("Run the Octopus MSCKF + SLAM backend with this recording's VOBS and calibration.");
  _vioRun->setPopupMode(QToolButton::MenuButtonPopup);
  auto* menu = new QMenu(_vioRun);
  menu->addAction("Choose backend…", this, [this] { chooseBackend(this); });
  _vioRun->setMenu(menu);
  top->insertWidget(top->indexOf(_showHealth) + 1, _vioRun);
  _vioRun->hide();

  _vioBar = new QWidget(this);
  _vioBar->setObjectName("vioReplayBar");
  _vioBar->setStyleSheet("QWidget#vioReplayBar {background:#edf4fa; border:1px solid #cddde9; border-radius:4px;}"
                         "QLabel {color:#214765;} QProgressBar {background:#d2e0ec; border:0; border-radius:3px;}"
                         "QProgressBar::chunk {background:#1874ba; border-radius:3px;}");
  auto* row = new QHBoxLayout(_vioBar);
  row->setContentsMargins(10, 5, 8, 5);
  _vioStatus = new QLabel(_vioBar);
  _vioStatus->setObjectName("vioReplayStatus");
  _vioStatus->setTextFormat(Qt::PlainText);
  _vioStatus->setWordWrap(true);
  row->addWidget(_vioStatus, 1);
  _vioProgress = new QProgressBar(_vioBar);
  _vioProgress->setTextVisible(false);
  _vioProgress->setFixedSize(175, 7);
  row->addWidget(_vioProgress);
  _vioPeak = new QPushButton(_vioBar);
  _vioPeak->setObjectName("vioPeakXY");
  _vioPeak->setToolTip("Seek to the largest horizontal separation between matched poses");
  _vioPeak->hide();
  row->addWidget(_vioPeak);
  connect(_vioPeak, &QPushButton::clicked, this, [this] {
    if (auto* grid = _plotTabs->currentGrid())
      _cameras->plotTime(grid->property("vioPeakTime").toDouble(), true);
  });
  connect(_plotTabs, &ULogPlotTabs::currentGridChanged, this, &ULogViewerWindow::updateVioSummary);
  plots->insertWidget(1, _vioBar);
  _vioBar->hide();
  connect(_vioRun, &QToolButton::clicked, this, [this] {
    if (_vioJob)
      _vioJob->cancel();
    else
      runVioReplay();
  });
}

void ULogViewerWindow::resetVioReplay()
{
  _vioRun->hide();
  _vioBar->hide();
  _vioRuns.clear();
}

void ULogViewerWindow::runVioReplay()
{
  _tabs->setCurrentIndex(0);
  _vioBar->show();
  _vioPeak->hide();
  _vioProgress->hide();
  const auto& series = _parser->timeseries();
  auto odom = series.find("/vio/odom");
  if (odom == series.end())
  {
    _vioStatus->setText("Reopen the MCAP with /vio/odom selected to compare visual poses.");
    return;
  }
  auto engine = backend();
  if (engine.isEmpty())
    engine = chooseBackend(this);
  if (engine.isEmpty())
  {
    _vioStatus->setText("Choose octopus_vio_replay from the VIO Replay menu to begin.");
    return;
  }
  _openButton->setEnabled(false);
  _vioRun->setText("Stop replay");
  _vioRun->menu()->setEnabled(false);
  _vioStatus->setToolTip(engine);
  _vioStatus->setText("Starting MSCKF + SLAM…");
  _vioProgress->setValue(0);
  _vioProgress->show();
  _vioJob = new VioReplay(this);
  connect(_vioJob, &VioReplay::progress, this, [this](int percent, int frames) {
    _vioProgress->setValue(percent);
    _vioStatus->setText(QString("VIO Replay   ·   MSCKF + SLAM   ·   %1% read   ·   %2 frames").arg(percent).arg(frames));
  });
  connect(_vioJob, &VioReplay::finished, this, [this](const QString& error, int, int) {
    auto* job = _vioJob;
    _vioJob = nullptr;
    job->deleteLater();
    _openButton->setEnabled(true);
    _vioRun->setText("VIO Replay");
    _vioRun->menu()->setEnabled(true);
    _vioProgress->hide();
    if (!error.isEmpty())
    {
      _vioStatus->setText(error);
      return;
    }
    showVioComparison(job->takeComparison(), job->summary());
  });
  _vioJob->start(engine, _loadedPath, odom->second);
}

void ULogViewerWindow::updateVioSummary()
{
  if (_vioJob)
    return;
  const auto* grid = _plotTabs->currentGrid();
  const bool comparison = grid && grid->property("vioComparison").toBool();
  _vioBar->setVisible(comparison);
  _vioPeak->setVisible(comparison);
  if (comparison)
  {
    _vioStatus->setText(grid->property("vioSummary").toString());
    _vioStatus->setToolTip(grid->property("vioEngine").toString());
    _vioPeak->setText(grid->property("vioPeak").toString());
  }
}

void ULogViewerWindow::showVioComparison(LogSource::Timeseries series, const QJsonObject& summary)
{
  const QString name = QString("VIO %1").arg(_vioRuns.size() + 1);
  const auto& ts = _vioRuns.emplace(name.toStdString(), std::move(series)).first->second;
  _curveSearch->clear();
  auto* item = addCurveTopic(name, ts);
  item->setExpanded(true);
  _curveTree->scrollToItem(item, QAbstractItemView::PositionAtTop);
  auto stats = statistics(name, ts, summary, _logStartUsec);
  if (!_cameras->available())
    stats.text += "   ·   No video index";
  const auto engine = _vioStatus->toolTip();
  for (const auto& [title, layout] : comparisonLayouts(name, ts))
  {
    auto* grid = _plotTabs->addTab(name + " · " + title);
    grid->setProperty("vioComparison", true);
    grid->setProperty("vioSummary", stats.text);
    grid->setProperty("vioEngine", engine);
    grid->setProperty("vioPeak", stats.peak);
    grid->setProperty("vioPeakTime", stats.peakTime);
    grid->restoreLayout({{"root", layout}}, [this](const QString& key) { return curveData(key); });
    grid->zoomAllToFit();
  }
  updateVioSummary();

  _tabs->setCurrentIndex(0);
  _showVideo->setChecked(_cameras->available());
  _cameras->setPanels(_showVideo->isChecked(), true);
  const double first = (ts.timestamps.front() - _logStartUsec) / 1e6;
  const double last = (ts.timestamps.back() - _logStartUsec) / 1e6;
  const double now = _cameras->presentedTime();
  _cameras->plotTime(now >= first && now <= last ? now : first, true);
}
