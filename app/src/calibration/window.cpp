#include "window.h"

#include "continuity_panel.h"
#include "job.h"
#include "mcap_parser.h"
#include "views.h"
#include <QtWidgets>
#include <cmath>
namespace calibration
{
namespace
{
using Action = std::function<void()>;
QString durationText(qint64 seconds)
{
  return QString("%1:%2").arg(seconds / 60).arg(seconds % 60, 2, 10, QLatin1Char('0'));
}
QPushButton* button(QString text, Action click, bool primary = false)
{
  auto* b = new QPushButton(text);
  if (primary)
    b->setProperty("primary", true);
  b->setCursor(Qt::PointingHandCursor);
  QObject::connect(b, &QPushButton::clicked, b, [click] { click(); });
  return b;
}
QHBoxLayout* line(QVBoxLayout* parent)
{
  auto* r = new QHBoxLayout;
  parent->addLayout(r);
  return r;
}
QWidget* holder(QLayout* layout)
{
  auto* w = new QWidget;
  w->setLayout(layout);
  layout->setContentsMargins(0, 0, 0, 0);
  return w;
}
QString defaultRoot()
{
  QString dir = QStandardPaths::writableLocation(QStandardPaths::AppConfigLocation) + "/config";
  if (!QDir().mkpath(dir))
    throw std::runtime_error("Cannot create calibration settings folder");
  QDir defaults(":/config");
  for (auto name : defaults.entryList(QDir::Files))
  {
    QFile src(defaults.filePath(name));
    QString dest = QDir(dir).filePath(name);
    if (QFile::exists(dest))
      continue;
    QSaveFile f(dest);
    if (!src.open(QIODevice::ReadOnly) || !f.open(QIODevice::WriteOnly) ||
        f.write(src.readAll()) != src.size() || !f.commit())
      throw std::runtime_error("Cannot initialize local defaults");
  }
  return dir;
}
class Window final : public QWidget
{
  QTemporaryDir temp;
  QMap<QString, QLineEdit*> fields;
  QMap<QString, QCheckBox*> flags;
  QMap<QString, QDoubleSpinBox*> numbers;
  QMap<QString, QComboBox*> lenses;
  QJsonObject defaults;
  QHBoxLayout* models;
  QComboBox* cameras;
  QTabWidget* tabs;
  QWidget* form;
  QPlainTextEdit* log;
  QLabel *status, *time, *info;
  QProgressBar* busy;
  QPushButton* stop;
  QTimer timer;
  QElapsedTimer elapsed;
  Job* job = nullptr;
  ContinuityPanel* panel;
  std::unique_ptr<McapParser> recording;
  RigView* rig;
  QString loadedRig, localPreset;
  int scanOnLoad = 0;
  QCheckBox* showLog;
  QJsonObject input, lastScan;
  double duration = 0;
  QPushButton* scanButton;
  QLabel *ranges, *destination;
  QMap<QString, QLabel*> lengths;
  QMap<QString, Timeline*> charts;
  QMap<QString, QPushButton*> runButtons;
  void updateCharts(const QJsonObject& data, bool jointOnly)
  {
    for (auto key : charts.keys())
    {
      if (jointOnly && key != "joint")
        continue;
      auto* chart = charts[key];
      chart->scan = data;
      chart->scan["duration"] = duration;
      chart->parentWidget()->setVisible(!data.isEmpty());
      chart->update();
    }
    updateRanges();
  }
  QMenu* menu(QHBoxLayout* row, QString text)
  {
    auto* b = new QPushButton(text);
    auto* m = new QMenu(b);
    b->setMenu(m);
    b->setProperty("hasMenu", true);
    row->addWidget(b);
    return m;
  }
  void clearScan()
  {
    lastScan = {};
    updateCharts({}, false);
    scanButton->setText("Scan quality windows");
    for (bool imu : {false, true})
      interval(imu, 0, 0);
  }
  void reviewScan()
  {
    auto data = lastScan;
    data["duration"] = duration;
    auto current = snapshot();
    data["currentStereo"] = current["stereo"];
    data["currentJoint"] = current["joint"];
    showScan(this, data, false,
             [this](bool imu, double a, double b)
             {
               interval(imu, a, b);
               if (tabs->currentIndex() == 0 && b > a)
                 tabs->setCurrentIndex(imu ? 3 : 2);
             });
  }
  void updateRanges()
  {
    QStringList summary;
    bool allValid = duration > 0;
    for (QString k : {"stereo", "joint"})
    {
      if (!lengths.contains(k))
        continue;
      auto left = value(k + "From"), right = value(k + "To");
      bool l, r;
      double a = left.toDouble(&l), b = right.toDouble(&r);
      bool blank = left.isEmpty() && right.isEmpty();
      bool valid = l && r && a >= 0 && b > a && a < duration && std::isfinite(b);
      bool ready = scanButton->isEnabledTo(form) && duration > 0 && (blank || valid);
      allValid = allValid && ready;
      runButtons[k]->setEnabled(ready);
      auto* chart = charts[k];
      chart->selected =
          valid ? QJsonArray{a, qMin(b, duration)} : QJsonArray{0., std::floor(duration * 1000) / 1000};
      chart->update();
      QString detail =
          blank          ? "Default"
          : !valid       ? "Check range"
          : b > duration ? "Clipped to " + QString::number(std::floor(duration * 1000) / 1000, 'f', 3) + " s"
                         : QString::number(b - a, 'f', 3) + " s";
      lengths[k]->setText(detail);
      lengths[k]->setStyleSheet(blank || valid ? "color:#006b66;" : "color:#b44321;");
      if (!blank)
        summary << (k == "joint" ? QString("Camera-IMU  ") : QString("Stereo  ")) +
                       (valid
                            ? left + " – " +
                                  QString::number(qMin(b, std::floor(duration * 1000) / 1000), 'f', 3) + " s"
                            : "Check range");
    }
    runButtons["both"]->setEnabled(allValid);
    ranges->setText(summary.join("    •    "));
  }
  void describeDestination()
  {
    destination->setStyleSheet({});
    auto path = value("dest");
    destination->setText(
        path.isEmpty() ? "Choose a destination, or leave blank to save beside the camchain."
        : QFileInfo::exists(path)
            ? "Existing YAML   ·   Review changes before saving. A backup is created for each update."
            : "New YAML   ·   Missing folders and rig sections will be created when you save.");
  }
  QLineEdit* edit(QString id, QString text = {})
  {
    auto* e = new QLineEdit(text);
    e->setObjectName(id);
    fields[id] = e;
    e->setClearButtonEnabled(true);
    e->setMinimumWidth(45);
    return e;
  }
  QString value(QString key) const
  {
    return fields.value(key)->text().trimmed();
  }
  void set(QString key, QString v)
  {
    fields[key]->setText(v);
    fields[key]->setCursorPosition(0);
  }
  QCheckBox* flag(QString key, QString label, bool checked = false)
  {
    auto* b = new QCheckBox(label);
    b->setChecked(checked);
    b->setObjectName(key);
    flags[key] = b;
    return b;
  }
  QDoubleSpinBox* num(QString key, double initial, double low, double high, int decimals = 2)
  {
    auto* s = new QDoubleSpinBox;
    s->setObjectName(key);
    s->setDecimals(decimals);
    s->setRange(low, high);
    s->setValue(initial);
    numbers[key] = s;
    return s;
  }
  QHBoxLayout* pathRow(QString key, QString caption, QString mode = "yaml")
  {
    auto* r = new QHBoxLayout;
    auto* label = new QLabel(caption);
    label->setMinimumWidth(118);
    r->addWidget(label);
    auto* field = edit(key);
    r->addWidget(field, 1);
    auto* browse = button(
        key == "mcap"   ? "Open MCAP…"
        : key == "dest" ? "New or existing…"
                        : "…",
        [=]
        {
          QString start = value(key), filter = mode == "mcap"                     ? "Recordings (*.mcap)"
                                               : mode == "png"                    ? "PNG (*.png)"
                                               : mode == "yaml" || mode == "save" ? "YAML (*.yaml *.yml)"
                                                                                  : "All files (*)";
          if (key == "dest" && start.isEmpty())
            start = QFileInfo(value("applyChain")).absolutePath() + "/octopus_rig.yaml";
          if (key == "applyChain" || key == "companion")
          {
            filter =
                key == "companion"
                    ? "Camera-IMU (*-camchain-imucam.yaml);;YAML (*.yaml *.yml)"
                    : "Calibration results (*-camchain-imucam.yaml *-camchain.yaml);;YAML (*.yaml *.yml)";
            if (start.isEmpty())
              start = key == "companion" ? value("applyChain") : value("output");
          }
          if (start.isEmpty())
            start = value("mcap");
          QString p;
          if (mode == "dir")
            p = QFileDialog::getExistingDirectory(this, caption, start);
          else if (mode == "save" || mode == "png")
            p = QFileDialog::getSaveFileName(this, caption, start, filter, nullptr,
                                             key == "dest" ? QFileDialog::DontConfirmOverwrite
                                                           : QFileDialog::Options());
          else
            p = QFileDialog::getOpenFileName(this, caption, start, filter);
          if (p.isEmpty())
            return;
          if (key == "dest" && QFileInfo(p).suffix().isEmpty())
            p += ".yaml";
          set(key, p);
          if (key == "mcap")
            load(p);
          if (key == "rig")
            startJob("rig");
          if (key == "cameraChain")
            startJob("chain", {{"chain", p}});
          if (key == "stationary")
            set("plot", QFileInfo(p).absolutePath() + "/" + QFileInfo(p).completeBaseName() + "-allan.png");
        });
    browse->setToolTip((key == "dest" ? "Create or update " : "Browse for ") + caption);
    browse->setAccessibleName(browse->toolTip());
    if (key == "mcap")
      browse->setShortcut(QKeySequence::Open);
    r->addWidget(browse);
    return r;
  }
  void resetDefaults()
  {
    QString dir = defaultRoot() + "/";
    set("target", dir + "april_6x6_big.yaml");
    set("imu", dir + "imu_icm42688.yaml");
    localPreset = dir + "octopus_rig.yaml";
    set("config", localPreset);
    set("dest", {});
    describeDestination();
    loadedRig.clear();
  }
  void note(QString text)
  {
    if (!job && !text.startsWith("\n"))
    {
      status->setText(text.section('\n', 0, 0));
      status->setToolTip(text);
    }
    log->appendPlainText(text);
    log->verticalScrollBar()->setValue(log->verticalScrollBar()->maximum());
  }
  void open(QString path)
  {
    if (!QFileInfo::exists(path) || !QDesktopServices::openUrl(QUrl::fromLocalFile(path)))
      note("Cannot open " + path);
  }
  void folder()
  {
    auto dir =
        QFileDialog::getExistingDirectory(this, "Recording folder", QFileInfo(value("mcap")).absolutePath());
    if (dir.isEmpty())
      return;
    auto files = QDir(dir).entryList({"*.mcap"}, QDir::Files, QDir::Name);
    if (files.isEmpty())
    {
      note("No MCAP found in " + dir);
      return;
    }
    auto name =
        files.size() == 1 ? files.first() : QInputDialog::getItem(this, "Select MCAP", dir, files, 0, false);
    if (!name.isEmpty())
      load(dir + "/" + name);
  }
  void invalidate()
  {
    panel->setReport(nullptr, {});
    recording.reset();
    info->setText("Open a recording to check timing");
    duration = 0;
    scanButton->setEnabled(false);
    clearScan();
    for (QString k :
         {"cameraChain", "applyChain", "companion", "jointFrom", "jointTo", "stereoFrom", "stereoTo"})
      set(k, {});
  }
  void load(QString path)
  {
    if (job || path.isEmpty())
      return;
    QFileInfo f(path);
    if (f.isDir())
    {
      auto candidates = QDir(path).entryList({"*.mcap"}, QDir::Files);
      if (candidates.size() == 1)
        load(QDir(path).filePath(candidates.first()));
      else
        note("Select one MCAP with Folder…");
      return;
    }
    if (!f.isFile())
    {
      note("Recording not found: " + path);
      return;
    }
    invalidate();
    if (value("config") == localPreset)
      set("dest", {});
    set("mcap", f.absoluteFilePath());
    QString stem = f.completeBaseName();
    if (stem.contains("imu", Qt::CaseInsensitive))
    {
      set("stationary", f.absoluteFilePath());
      set("plot", f.absolutePath() + "/" + stem + "-allan.png");
    }
    set("output", f.absolutePath() + "/" + stem + "_athena");
    set("name", stem);
    int page = tabs->currentIndex();
    scanOnLoad = (page == 2 || page == 3) && flags["autoScan"]->isChecked() ? page : 0;
    if (!scanOnLoad)
      tabs->setCurrentIndex(0);
    startJob("continuity");
  }
  void updateModels()
  {
    QMap<QString, QString> old;
    for (auto k : lenses.keys())
      old[k] = lenses[k]->currentText();
    lenses.clear();
    while (auto* it = models->takeAt(0))
    {
      delete it->widget();
      delete it;
    }
    for (auto id : cameras->currentText().simplified().split(' '))
    {
      if (id.isEmpty() || lenses.contains(id) || lenses.size() >= 4)
        continue;
      auto* combo = new QComboBox;
      combo->addItems({"pinhole-equi", "pinhole-radial", "ds-none", "pinhole-none"});
      combo->setCurrentText(old.value(id, defaults[id].toString("pinhole-equi")));
      models->addWidget(new QLabel("CSI " + id));
      models->addWidget(combo);
      lenses[id] = combo;
    }
    models->addStretch();
  }
  void interval(bool imu, double a, double b, bool quiet = false)
  {
    QString key = imu ? "joint" : "stereo";
    if (b <= a)
    {
      set(key + "From", {});
      set(key + "To", {});
      return;
    }
    set(key + "From", QString::number(a, 'f', 3));
    set(key + "To", QString::number(b, 'f', 3));
    if (!quiet)
      note(key + "   " + value(key + "From") + " – " + value(key + "To") + " s");
  }
  void tools(QVBoxLayout* v, bool imu)
  {
    QString key = imu ? "joint" : "stereo";
    auto* frame = new QWidget;
    auto* visual = new QVBoxLayout(frame);
    visual->setContentsMargins(0, 4, 0, 6);
    auto* chart = charts[key] = new Timeline;
    chart->setObjectName(key + "Timeline");
    chart->setCursor(Qt::SizeHorCursor);
    chart->setMinimumHeight(160);
    chart->setMaximumHeight(280);
    chart->change = [=](double a, double b) { interval(imu, a, b, true); };
    visual->addWidget(chart, 1);
    visual->addWidget(new QLabel("Drag either edge to adjust the interval.   •   Dashed line: minimum tags   "
                                 "•   Red: excluded for Camera-IMU"));
    v->addWidget(frame, 3);
    frame->hide();
    auto* r = line(v);
    for (QString side : {"From", "To"})
    {
      r->addWidget(new QLabel(side + " (s)"));
      auto* e = edit(key + side);
      r->addWidget(e);
      e->setMaximumWidth(128);
      e->setPlaceholderText(side == "From" ? "Start" : "End");
      auto* valid = new QDoubleValidator(0, 9999999, 6, e);
      valid->setNotation(QDoubleValidator::StandardNotation);
      auto locale = QLocale::c();
      locale.setNumberOptions(QLocale::RejectGroupSeparator);
      valid->setLocale(locale);
      e->setValidator(valid);
      connect(e, &QLineEdit::textChanged, this, [this] { updateRanges(); });
    }
    lengths[key] = new QLabel("Default");
    r->addWidget(lengths[key]);
    r->addWidget(button("Reset", [=] { interval(imu, 0, 0); }));
    r->addStretch();
    r->addWidget(new QLabel("Sample Hz"));
    r->addWidget(num(key + "Hz", imu ? 0 : 4, 0, 1000));
    numbers[key + "Hz"]->setSpecialValueText("All frames");
    auto* b = line(v);
    auto* results = menu(b, "Results");
    results->addAction("Diagnostics", this,
                       [=] {
                         startJob("diagnostics",
                                  {{"chain", prefix() + (imu ? "-camchain-imucam.yaml" : "-camchain.yaml")}});
                       });
    results->addAction("Open PDF", this,
                       [=] { open(prefix() + (imu ? "-report-imucam.pdf" : "-report-cam.pdf")); });
    results->addAction("Results folder", this, [this] { open(value("output")); });
    b->addStretch();
    if (!imu)
      b->addWidget(runButtons["stereo"] = button("Stereo only", [this] { startJob("stereo"); }));
    b->addWidget(
        runButtons[imu ? "joint" : "both"] = button(
            imu ? "Run Camera-IMU" : "Run stereo + IMU", [=] { startJob(imu ? "joint" : "both"); }, true));
    v->addStretch();
  }
  QString prefix() const
  {
    return QDir(value("output")).filePath(value("name"));
  }
  QVBoxLayout* page(QString name, bool scroll = true)
  {
    auto* w = new QWidget;
    w->setObjectName("calibrationPage");
    if (scroll)
    {
      auto* area = new QScrollArea;
      area->setWidgetResizable(true);
      area->setWidget(w);
      area->setFrameShape(QFrame::NoFrame);
      tabs->addTab(area, name);
    }
    else
      tabs->addTab(w, name);
    auto* v = new QVBoxLayout(w);
    if (name != "Continuity" && name != "Rig 3D View")
    {
      const QMap<QString, QString> titles{{"Stereo cameras", "Stereo calibration"},
                                          {"Camera-IMU", "Camera and IMU alignment"},
                                          {"Setup", "Calibration settings"},
                                          {"IMU Allan", "IMU noise analysis"},
                                          {"Apply to config", "Build a rig configuration"}};
      auto* title = new QLabel(titles.value(name, name));
      title->setStyleSheet("font-size:18px; font-weight:600; color:#163c50;");
      v->addWidget(title);
    }
    v->setSpacing(12);
    v->setContentsMargins(16, 14, 16, 14);
    return v;
  }
  void setup()
  {
    auto* v = page("Setup");
    v->addLayout(pathRow("target", "AprilGrid"));
    v->addLayout(pathRow("output", "Results folder", "dir"));
    auto* name = line(v);
    name->addWidget(new QLabel("Results name"));
    name->addWidget(edit("name"));
    name->addStretch();
    auto* params = line(v);
    params->addWidget(new QLabel("Sigma (px)"));
    params->addWidget(num("sigma", 1, .001, 100, 3));
    params->addWidget(new QLabel("Sync (ms)"));
    params->addWidget(num("tolerance", 10, .001, 1000, 3));
    params->addStretch();
    auto* opts = line(v);
    opts->addWidget(flag("reuse", "Reuse verified detections", true));
    opts->addWidget(flag("pdf", "PDF", true));
    opts->addWidget(flag("verbose", "Verbose"));
    opts->addWidget(flag("autoScan", "Scan on load in calibration tabs", true));
    opts->addStretch();
    v->addWidget(new QLabel("Native calibration engine   •   Local presets in " + defaultRoot()));
    v->addLayout(pathRow("config", "Rig YAML"));
    auto* bar = line(v);
    bar->addWidget(button("Use local presets", [this] { resetDefaults(); }));
    bar->addWidget(button(
        "Save setup",
        [this]
        {
          QSettings s("Athena", "AthenaCalibration");
          for (QString key : {"target", "imu", "config"})
            s.setValue("Calibration/" + key, value(key));
          note("Saved Athena calibration settings.");
        },
        true));
    bar->addStretch();
    v->addStretch();
  }
  void exportDialog()
  {
    QDialog d(this);
    d.setWindowTitle("Timing checks and exports");
    QFormLayout f(&d);
    QMap<QString, QLineEdit*> opts;
    for (QString key : {"stream", "hz", "gap-ms", "camera-hz", "camera-gap-ms"})
    {
      auto* e = new QLineEdit;
      opts[key] = e;
      e->setPlaceholderText("Automatic");
      f.addRow(key, e);
    }
    opts["stream"]->setText(value("topic"));
    opts["camera-hz"]->setText("30");
    QCheckBox save("Export IMU and camera CSV + PNG in a new folder");
    f.addRow(&save);
    auto* ok = button("Run", [&d] { d.accept(); }, true);
    f.addRow(ok);
    if (!d.exec())
      return;
    QJsonObject extra;
    for (auto k : opts.keys())
      extra[k] = opts[k]->text().trimmed();
    if (save.isChecked())
    {
      auto path = QFileDialog::getExistingDirectory(this, "Export directory", value("output"));
      if (path.isEmpty())
        return;
      QTemporaryDir dir(path + "/timing-XXXXXX");
      if (!dir.isValid())
        return;
      dir.setAutoRemove(false);
      for (QString k : {"csv", "png", "camera-csv", "camera-png"})
        extra[k] = dir.filePath((k.startsWith("camera") ? "cameras." : "imu.") + k.section('-', -1));
      note("Export directory: " + dir.path());
    }
    startJob("exports", extra);
  }
  void pages()
  {
    auto* v = page("Continuity", false);
    auto* bar = line(v);
    auto* more = menu(bar, "Timing tools");
    more->addAction("Check continuity again", this, [this] { startJob("continuity"); });
    more->addAction("Custom thresholds and exports…", this, [this] { exportDialog(); });
    more->addAction("Open in Log Viewer", this,
                    [this]
                    {
                      auto viewer = QCoreApplication::applicationDirPath() + "/Athena";
#ifdef Q_OS_WIN
                      viewer += ".exe";
#endif
                      if (!QFileInfo(value("mcap")).isFile() ||
                          !QProcess::startDetached(viewer, {"--plot", value("mcap")}))
                        note("Open a recording and install Athena beside this executable.");
                    });
    bar->addWidget(new QLabel("Inspect gaps and sample timing, then scan for usable calibration intervals."),
                   1);
    panel = new ContinuityPanel(this, more);
    v->addWidget(panel, 1);
    v = page("IMU Allan");
    v->addWidget(new QLabel("Select a stationary recording. Analysis alone writes only the plot. YAML output "
                            "requires confirmation."));
    v->addLayout(pathRow("stationary", "Stationary MCAP", "mcap"));
    v->addLayout(pathRow("plot", "Allan plot", "png"));
    v->addLayout(pathRow("allanRig", "Rig YAML"));
    v->addLayout(pathRow("yaml", "Kalibr output", "save"));
    fields["yaml"]->setPlaceholderText("Optional IMU YAML");
    bar = line(v);
    bar->addWidget(new QLabel("Topic"));
    bar->addWidget(edit("allanTopic", "/imu/data"));
    bar->addWidget(new QLabel("Kalibr inflation"));
    bar->addWidget(num("inflate", 5, .01, 1000));
    bar->addWidget(new QLabel("VIO inflation"));
    bar->addWidget(num("vioInflate", 5, .01, 1000));
    bar->addWidget(flag("write", "Update rig YAML"));
    bar = line(v);
    auto* allan = menu(bar, "Recording tools");
    allan->addAction("Check continuity", this, [this] { load(value("stationary")); });
    allan->addAction("Open Allan plot", this, [this] { open(value("plot")); });
    bar->addStretch();
    bar->addWidget(button("Analyze", [this] { startJob("allan", {{"write", false}, {"yaml", ""}}); }, true));
    bar->addWidget(button("Save calibration…",
                          [this]
                          {
                            if (!flags["write"]->isChecked() && value("yaml").isEmpty())
                            {
                              note("Choose an IMU output or enable rig update.");
                              return;
                            }
                            auto dest =
                                value("yaml") + "\n" + (flags["write"]->isChecked() ? value("config") : "");
                            if (confirm("Write IMU calibration?", dest))
                              startJob("allan");
                          }));
    v->addStretch();

    v = page("Stereo cameras");
    v->addWidget(
        new QLabel("Camera models   ·   Adjust the target, sync tolerance and output folder in Setup."));
    models = line(v);
    bar = line(v);
    bar->addWidget(flag("unsynced", "Allow unsynchronised cameras (> 2 ms skew)"));
    bar->addStretch();
    v->addWidget(new QLabel("For stereo + IMU, blank windows are selected automatically for each stage. A "
                            "standalone blank window uses the whole recording."));
    tools(v, false);
    v = page("Camera-IMU");
    v->addLayout(pathRow("cameraChain", "Stereo chain"));
    v->addLayout(pathRow("imu", "IMU YAML"));
    bar = line(v);
    bar->addWidget(new QLabel("Topic"));
    bar->addWidget(edit("topic", "/imu/data"));
    bar->addWidget(new QLabel("Iterations"));
    bar->addWidget(num("iterations", 30, 1, 10000, 0));
    bar->addWidget(flag("time", "Estimate time offset", true));
    bar->addWidget(flag("recompute", "Refine stereo extrinsics"));
    v->addWidget(new QLabel(
        "Use a window with reliable IMU coverage. Leave both limits blank to use the entire recording."));
    tools(v, true);
    v = page("Apply to config");
    auto* guide = new QLabel("Select one 4-camera *-camchain-imucam.yaml (leave Other pair empty), or one "
                             "per stereo pair. CSI slots come from camera topics. For stereo geometry alone, "
                             "select a single *-camchain.yaml.");
    guide->setWordWrap(true);
    v->addWidget(guide);
    v->addLayout(pathRow("applyChain", "Primary result"));
    v->addLayout(pathRow("companion", "Other pair"));
    fields["applyChain"]->setPlaceholderText("Camera-IMU result, e.g. csi23_1080p-camchain-imucam.yaml");
    fields["companion"]->setPlaceholderText(
        "Optional · choose a different pair’s *-camchain-imucam.yaml or leave empty");
    auto* dest = pathRow("dest", "VIO output YAML", "save");
    v->addLayout(dest);
    fields["dest"]->setPlaceholderText("Choose a new or existing .yaml file");
    destination = new QLabel;
    destination->setObjectName("rigStatus");
    destination->setTextFormat(Qt::PlainText);
    destination->setTextInteractionFlags(Qt::TextSelectableByMouse);
    destination->setWordWrap(true);
    v->addWidget(destination);
    auto* hint = new QLabel("Preview is read-only. For a new four-camera rig, choose CSI01 and CSI23 "
                            "Camera-IMU results. Incomplete rigs can only be saved as drafts.");
    hint->setWordWrap(true);
    v->addWidget(hint);
    bar = line(v);
    bar->addWidget(
        button("Diagnostics", [this] { startJob("diagnostics", {{"chain", value("applyChain")}}); }));
    bar->addStretch();
    bar->addWidget(button(
        "Preview",
        [this]
        {
          if (value("applyChain").isEmpty())
          {
            destination->setText("Choose a primary result before reviewing.");
            return;
          }
          if (value("dest").isEmpty())
            set("dest", QFileInfo(value("applyChain")).absolutePath() + "/octopus_rig.yaml");
          if (QFileInfo(value("dest")).suffix().isEmpty() && !QFileInfo(value("dest")).isDir())
            set("dest", value("dest") + ".yaml");
          startJob("diff");
        },
        true));
    v->addStretch();
    v = page("Rig 3D View");
    bar = pathRow("rig", "Rig YAML");
    bar->addWidget(button("Reload", [this] { startJob("rig"); }, true));
    v->addLayout(bar);
    rig = new RigView(this);
    v->addWidget(rig, 1);
    setup();
    for (QString k : {"rig", "allanRig"})
    {
      connect(fields[k], &QLineEdit::textChanged, fields["config"], &QLineEdit::setText);
      connect(fields["config"], &QLineEdit::textChanged, fields[k], &QLineEdit::setText);
    }
  }
  bool confirm(QString title, QString text)
  {
    return QMessageBox::warning(this, title, text, QMessageBox::Yes | QMessageBox::Cancel,
                                QMessageBox::Cancel) == QMessageBox::Yes;
  }
  void controls(QVBoxLayout* v)
  {
    auto* file = pathRow("mcap", "Recording", "mcap");
    auto* browseFolder = button("Folder…", [this] { folder(); });
    browseFolder->setShortcut(QKeySequence("Ctrl+Shift+O"));
    file->addWidget(browseFolder);
    fields["mcap"]->setPlaceholderText("Choose an MCAP or paste a path and press Enter");
    connect(fields["mcap"], &QLineEdit::returnPressed, this, [this] { load(value("mcap")); });
    v->addLayout(file);
    auto* r = line(v);
    info = new QLabel("Open a recording to check timing");
    info->setMinimumWidth(190);
    r->addWidget(info);
    ranges = new QLabel;
    ranges->setStyleSheet("color:#006a72;font-weight:600;");
    ranges->setWordWrap(true);
    r->addWidget(ranges, 1);
    r->addWidget(new QLabel("CSI"));
    cameras = new QComboBox;
    cameras->setObjectName("cameras");
    cameras->setEditable(true);
    cameras->addItems({"0 1", "2 3", "0 1 2 3"});
    cameras->setMinimumWidth(90);
    r->addWidget(cameras);
    scanButton = button(
        "Scan quality windows",
        [this]
        {
          if (lastScan.isEmpty())
            startJob("scan");
          else
            reviewScan();
        },
        true);
    scanButton->setEnabled(false);
    r->addWidget(scanButton);
    auto* more = menu(r, "Options");
    auto* rescan = more->addAction("Rescan both stages", this, [this] { startJob("scan"); });
    auto* jointScan = more->addAction("Scan Camera-IMU only", this, [this] { startJob("scanJoint"); });
    connect(more, &QMenu::aboutToShow, this,
            [=]
            {
              rescan->setEnabled(scanButton->isEnabled());
              jointScan->setEnabled(scanButton->isEnabled());
            });
    more->addAction("Clear both ranges", this,
                    [this]
                    {
                      interval(false, 0, 0);
                      interval(true, 0, 0);
                    });
    more->addAction("Calibration settings", this, [this] { tabs->setCurrentIndex(6); });
    auto* header = new QHBoxLayout;
    header->addWidget(new QLabel("Target"));
    auto* targetName = new QLabel;
    header->addWidget(targetName);
    header->addStretch();
    header->addWidget(new QLabel("Frame time"));
    header->addWidget(num("seconds", 0, 0, 999999, 3));
    numbers["seconds"]->setSuffix(" s");
    header->addWidget(button("Preview corners", [this] { startJob("preview"); }));
    auto* options = holder(header);
    v->addWidget(options);
    options->hide();
    tabs = new QTabWidget;
    tabs->setObjectName("calibrationTabs");
    v->addWidget(tabs, 1);
    pages();
    connect(fields["target"], &QLineEdit::textChanged, this,
            [=](const QString& path)
            {
              targetName->setText(QFileInfo(path).fileName());
              clearScan();
            });
    connect(fields["topic"], &QLineEdit::textChanged, this, [this] { clearScan(); });
    connect(numbers["tolerance"], qOverload<double>(&QDoubleSpinBox::valueChanged), this,
            [this] { clearScan(); });
    connect(tabs, &QTabWidget::currentChanged, this,
            [=](int i)
            {
              options->setVisible(i == 2 || i == 3);
              if (i == 5 && QFileInfo(value("config")).isFile() && loadedRig != value("config") && !job)
                startJob("rig");
            });
    connect(cameras, &QComboBox::currentTextChanged, this,
            [this]
            {
              updateModels();
              clearScan();
            });
    connect(fields["mcap"], &QLineEdit::textEdited, this,
            [this]
            {
              invalidate();
              set("output", {});
              set("name", {});
            });

    connect(fields["dest"], &QLineEdit::textChanged, this, [this] { describeDestination(); });
    connect(fields["applyChain"], &QLineEdit::textChanged, this,
            [this](const QString& path)
            {
              if (QFileInfo(path).isFile() && value("dest").isEmpty())
                set("dest", QFileInfo(path).absolutePath() + "/octopus_rig.yaml");
            });
    for (QString key : {"applyChain", "companion"})
      connect(fields[key], &QLineEdit::textChanged, this, [this] { describeDestination(); });
    connect(fields["config"], &QLineEdit::textChanged, this,
            [this]
            {
              loadedRig.clear();
              rig->hide();
              auto path = value("config");
              set("dest", path == localPreset ? QString() : path);
              describeDestination();
            });
    updateModels();
  }
  QJsonObject snapshot()
  {
    QJsonObject q;
    for (auto key : fields.keys())
      q[key] = value(key);
    for (auto key : numbers.keys())
      q[key] = numbers[key]->value();
    for (auto key : flags.keys())
      q[key] = flags[key]->isChecked();
    q["temp"] = temp.path();
    q["prefix"] = prefix();
    QJsonArray ids, models;
    for (auto id : cameras->currentText().simplified().split(' '))
    {
      bool ok;
      auto n = id.toInt(&ok);
      ids.append(ok ? n : -1);
      models.append(lenses.contains(id) ? lenses[id]->currentText() : QString());
    }
    q["cameras"] = ids;
    q["models"] = models;
    for (QString k : {"joint", "stereo"})
    {
      QJsonArray range;
      for (QString side : {"From", "To"})
      {
        bool ok;
        auto n = value(k + side).toDouble(&ok);
        if (!value(k + side).isEmpty())
          range.append(ok && std::isfinite(n) ? n : -1);
      }
      q[k] = range;
    }
    return q;
  }
  void review(const QJsonObject& out)
  {
    auto* d = new QDialog(this);
    d->setWindowTitle("Preview VIO configuration");
    d->setAttribute(Qt::WA_DeleteOnClose);
    d->resize(size() * .9);
    auto* layout = new QVBoxLayout(d);
    bool create = out["create"].toBool(), draft = out["draft"].toBool();
    auto* title = new QLabel((draft ? QString("Draft only · Do not deploy") : QString("Four-camera rig")) +
                             "    /    " + out["basis"].toString());
    title->setStyleSheet(QString("font-size:17px;font-weight:bold;color:") +
                         (draft ? "#a74314;" : "#006b66;"));
    layout->addWidget(title);
    auto* path = new QLabel(value("dest"));
    path->setTextFormat(Qt::PlainText);
    path->setWordWrap(true);
    path->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(path);
    QStringList details, ids;
    for (auto id : out["updated"].toArray())
      ids << QString::number(id.toInt());
    details
        << "Updating CSI " + ids.join(", ") +
               (create
                    ? "   ·   New file"
                    : "   ·   Rewrites YAML formatting and comments. The original is saved as a .bak file.");
    for (QString key : {"messages", "errors", "warnings"})
      for (auto item : out[key].toArray())
        details << (key == "errors" ? "Error: " : key == "warnings" ? "Warning: " : "") + item.toString();
    if (out["sources"].toArray().size() == 1 && !value("companion").isEmpty())
    {
      auto* info = new QLabel("Same pair detected. Only the matching Camera-IMU solution will be written. To "
                              "add a different pair, cancel and select its Camera-IMU result.");
      info->setStyleSheet("color:#884410; background:#fff1dc; padding:8px;");
      info->setWordWrap(true);
      layout->addWidget(info);
    }
    auto* messages = new QPlainTextEdit(details.join('\n'));
    messages->setReadOnly(true);
    layout->addWidget(messages, 1);
    auto* pages = new QTabWidget;
    layout->addWidget(pages, 3);
    const bool hasOriginal = !out["original"].toString().trimmed().isEmpty();
    auto edits = out["changes"].toArray();
    auto* table = new QTableWidget(edits.size(), 3);
    table->setObjectName("rigChanges");
    table->setHorizontalHeaderLabels({"VIO field", "Current value", "Proposed value"});
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setAlternatingRowColors(true);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->verticalHeader()->hide();
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    for (int r = 0; r < edits.size(); ++r)
    {
      auto values = edits.at(r).toArray();
      for (int col = 0; col < 3; ++col)
      {
        auto text = values.at(col).toString();
        auto* item = new QTableWidgetItem(text.isEmpty() ? "—" : text);
        item->setToolTip(Qt::convertFromPlainText(text));
        table->setItem(r, col, item);
      }
    }
    table->resizeRowsToContents();
    if (!hasOriginal)
      table->hideColumn(1);
    pages->addTab(table, QString("Field changes (%1)").arg(edits.size()));
    QWidget* proposed = nullptr;
    for (QString key : {"original", "proposed"})
    {
      if (!hasOriginal && key == "original")
        continue;
      auto* text = new QPlainTextEdit(out[key].toString());
      text->setObjectName(key);
      text->setReadOnly(true);
      text->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
      text->setLineWrapMode(QPlainTextEdit::NoWrap);
      pages->addTab(text, key == "original" ? "Current YAML" : "Proposed VIO YAML");
      if (key == "proposed")
        proposed = text;
    }
    if (!hasOriginal || edits.isEmpty())
      pages->setCurrentWidget(proposed);
    auto* row = line(layout);
    auto* force = new QCheckBox("Override quality errors (unsafe for VIO)");
    const bool blocked = !out["errors"].toArray().isEmpty();
    force->setVisible(blocked);
    row->addWidget(force);
    row->addStretch();
    row->addWidget(button("Cancel", [d] { d->reject(); }));
    auto token = out["token"].toString();
    auto* save = button(
        draft ? "Save draft" : "Apply and save",
        [=]
        {
          bool overrideQuality = force->isChecked();
          if (overrideQuality &&
              !confirm("Override quality checks?", "This may write an unreliable calibration. Clock and "
                                                   "camera identity checks remain enforced."))
            return;
          d->accept();
          startJob("apply", {{"reviewToken", token}, {"force", overrideQuality}});
        },
        true);
    save->setAutoDefault(false);
    save->setEnabled(!blocked);
    connect(force, &QCheckBox::toggled, save, &QPushButton::setEnabled);
    row->addWidget(save);
    d->open();
  }
  void startJob(QString task, QJsonObject overrides = {})
  {
    if (job)
      return;
    if (!temp.isValid())
    {
      note("No writable temporary directory.");
      return;
    }
    if (task == "continuity")
    {
      info->setText("Checking IMU and camera timing…");
      duration = 0;
      scanButton->setEnabled(false);
      clearScan();
    }
    if (task == "exports")
      showLog->setChecked(true);
    if (task == "rig")
    {
      rig->hide();
      loadedRig.clear();
    }
    if (task == "both" || task == "stereo" || task == "joint")
    {
      if (value("name").isEmpty())
        set("name", QFileInfo(value("mcap")).completeBaseName());
      if (value("name").isEmpty() || QFileInfo(value("name")).fileName() != value("name") ||
          !QFileInfo(value("output")).isAbsolute())
      {
        note("Choose an output folder and a file name.");
        return;
      }
      if (task != "joint" && value("cameraChain") == prefix() + "-camchain.yaml")
        set("cameraChain", {});
      if (value("applyChain").startsWith(prefix() + "-camchain"))
        set("applyChain", {});
    }
    input = snapshot();
    for (auto it = overrides.begin(); it != overrides.end(); ++it)
      input[it.key()] = it.value();
    if (task == "apply" || task == "diff")
    {
      input["config"] = value("dest");
      input.remove("cameras");
    }
    if (task == "allan" && !input["plot"].toString().endsWith(".png", Qt::CaseInsensitive))
    {
      note("Select an Allan PNG output.");
      return;
    }
    job = new Job(task, input, this);
    connect(job, &Job::message, this, [this](QString s) { note(s); });
    connect(job, &Job::phase, this, [this](const QString& title)
            {
              status->setText(title);
              status->setToolTip(title);
              busy->resetFormat();
              busy->setRange(0, 0);
            });
    connect(job, &Job::detectionProgress, this,
            [this, clock = QElapsedTimer(), stage = QString()](int done, int total) mutable
            {
              if (!done || stage.isEmpty())
              {
                stage = status->text();
                clock.start();
              }
              busy->setRange(0, total);
              busy->setFormat(QString::number(100.0 * done / total, 'f', 1) + "%");
              busy->setValue(done);
              QString text = stage + QString(" · AprilGrid  %1/%2").arg(done).arg(total);
              // Only estimate image detection. Solver time depends on convergence.
              if (done > 0 && done < total && clock.elapsed() >= 1000)
              {
                const double seconds = clock.elapsed() * .001 * (total - done) / done;
                text += " · ~" + durationText(qint64(std::ceil(seconds))) + " left";
              }
              status->setText(text);
              status->setToolTip(text);
            });
    connect(job, &Job::progress, this,
            [this](int n)
            {
              busy->setMaximum(100);
              busy->setValue(n);
            });
    connect(job, &QThread::finished, this, [this] { finish(); });
    note("\n› " + task);
    form->setEnabled(false);
    busy->setRange(0, 0);
    busy->show();
    stop->show();
    stop->setEnabled(task != "apply" &&
                     !(task == "allan" && (input["write"].toBool() || !input["yaml"].toString().isEmpty())));
    elapsed.restart();
    timer.start(500);
    job->start();
  }
  void finish()
  {
    auto* done = job;
    job = nullptr;
    done->deleteLater();
    form->setEnabled(true);
    busy->hide();
    stop->hide();
    timer.stop();
    time->clear();
    const auto task = done->task;
    const auto out = done->result;
    for (QString key : {"stereo", "joint"})
      if (out.contains(key))
      {
        auto w = out[key].toArray();
        interval(key == "joint", w.at(0).toDouble(), w.at(1).toDouble());
      }
    for (QString key : {"cameraChain", "applyChain"})
      if (out.contains(key))
        set(key, out[key].toString());
    status->setText(task + (done->error.isEmpty() ? "   •   Complete" : "   •   Stopped"));
    status->setToolTip({});
    if (!done->error.isEmpty())
    {
      scanOnLoad = 0;
      showLog->setChecked(true);
      if (task == "continuity")
        info->setText(done->error == "Cancelled" ? "Timing check cancelled" : "Timing check failed · See log");
      if (task == "diff" || task == "apply")
      {
        destination->setText((task == "diff" ? "Review blocked · No file written. " : "Save failed · ") +
                             done->error);
        destination->setStyleSheet("color:#a74314; background:#fff1dc; padding:8px;");
      }
      note(done->error);
      return;
    }
    if (task == "continuity")
    {
      panel->setReport(nullptr, {});
      recording = std::move(done->recording);
      panel->setReport(&recording->continuityReport(), value("mcap"));
      startJob("inspect");
    }
    else if (task == "inspect")
    {
      auto topics = out["topics"].toObject();
      QStringList ids;
      for (int i = 0; i < 4; i++)
        if (topics.value(QString("/cam%1/image").arg(i)).toInt())
          ids << QString::number(i);
      info->setText(QString::number(out["duration"].toDouble(), 'f', 3) + " s    " +
                    out["clock"].toString().section('/', 0, 0));
      note(info->text() + "   CSI " + ids.join(", "));
      defaults = out["models"].toObject();
      if (!ids.isEmpty())
        cameras->setCurrentText(ids.join(" "));
      for (auto k : lenses.keys())
        lenses[k]->setCurrentText(defaults.value(k).toString("pinhole-equi"));
      duration = out["duration"].toDouble();
      numbers["seconds"]->setMaximum(duration);
      numbers["seconds"]->setValue(duration * .5);
      scanButton->setEnabled(!ids.isEmpty());
      updateRanges();
      if (!ids.isEmpty())
        status->setText("Recording ready   ·   Scan quality windows to choose your intervals");
      else
        info->setText(info->text() + "   ·   No camera streams");
      int scan = scanOnLoad;
      scanOnLoad = 0;
      if (scan && !ids.isEmpty())
        startJob(scan == 2 ? "scan" : "scanJoint");
    }
    else if (task == "chain")
    {
      note(out["summary"].toString());
      if (!out["ids"].toString().isEmpty())
        cameras->setCurrentText(out["ids"].toString());
    }
    else if (task == "scan" || task == "scanJoint")
    {
      if (task == "scan")
      {
        lastScan = out["scan"].toObject();
        updateCharts(lastScan, false);
        scanButton->setText("Review windows");
        reviewScan();
      }
      else
      {
        auto data = out["scan"].toObject();
        data["duration"] = duration;
        updateCharts(data, true);
        data["currentJoint"] = input["joint"];
        showScan(this, data, true, [this](bool i, double a, double b) { interval(i, a, b); });
      }
    }
    else if (task == "preview" || task == "diagnostics")
      showImages(this, out,
                 [this](double s)
                 {
                   numbers["seconds"]->setValue(s);
                   startJob("preview");
                 });
    else if (task == "rig")
    {
      rig->show();
      rig->display(out);
      loadedRig = value("config");
    }
    else if (task == "allan")
    {
      loadedRig.clear();
      if (!input["yaml"].toString().isEmpty())
        set("imu", input["yaml"].toString());
      showImages(this,
                 {{"pages", QJsonArray{QJsonObject{{"title", "Allan deviation"}, {"file", input["plot"]}}}}});
    }
    else if (task == "diff")
      review(out);
    else if (task == "apply")
    {
      loadedRig.clear();
      set("config", input["config"].toString());
      set("dest", input["config"].toString());
      auto selected = out["sources"].toArray();
      if (selected.size() == 1)
      {
        set("applyChain", selected.first().toString());
        set("companion", {});
      }
      describeDestination();
      auto msg = !out["changed"].toBool() ? QString("Already up to date")
                 : out["draft"].toBool()  ? QString("Draft saved · Do not deploy")
                                          : QString("Rig saved");
      msg += QString("   ·   Verified %1 bytes   ·   %2")
                 .arg(out["bytes"].toInt())
                 .arg(input["config"].toString());
      if (out.contains("backup"))
        msg += "   ·   Backup: " + out["backup"].toString();
      note(msg);
      destination->setText(msg);
      destination->setStyleSheet(out["draft"].toBool() ? "color:#884410; background:#fff1dc; padding:8px;"
                                                       : "color:#006a65; background:#dcf4ef; padding:8px;");
    }
    else if (task == "both" || task == "joint")
      tabs->setCurrentIndex(4);
    else if (task == "stereo")
      tabs->setCurrentIndex(3);
  }
  void closeEvent(QCloseEvent* event) override
  {
    if (job)
    {
      event->ignore();
      note("Stop the active job before closing this window.");
      return;
    }
    QWidget::closeEvent(event);
  }

public:
  explicit Window(QString file)
  {
    setWindowTitle("Athena   /   VIO Calibration");
    setObjectName("calibrationWindow");
    setAttribute(Qt::WA_DeleteOnClose);
    setStyleSheet(R"(
          QWidget#calibrationWindow { background:#edf2f6; }
          QWidget#calibrationPage { background:white; }
          #calibrationWindow QTabWidget::pane { background:white; border:1px solid #ccdae3; }
          #calibrationWindow QTabBar::tab { padding:9px 12px; background:#dce6ed; color:#365268; }
          #calibrationWindow QTabBar::tab:selected { background:white; color:#006a72; border-top:3px solid #008783; }
          #calibrationWindow QPushButton { padding:5px 9px; border:1px solid #b9cbd7; border-radius:4px; background:white; color:#173d57; }
          #calibrationWindow QPushButton:hover { background:#d9f0f1; }
          #calibrationWindow QPushButton[primary="true"] { background:#00756f; color:white; border-color:#006a65; }
          #calibrationWindow QPushButton:disabled { color:#869ba9; background:#e4ebef; }
          #calibrationWindow QLineEdit, #calibrationWindow QComboBox, #calibrationWindow QDoubleSpinBox { padding:3px; }
          #calibrationWindow QPushButton::menu-indicator { subcontrol-position:right center; right:4px; }
          #calibrationWindow QPushButton[hasMenu="true"] { padding-right:14px; }
          #calibrationWindow QPushButton[primary="true"]:hover { background:#005d58; }
          #calibrationWindow QMenu { background:white; color:#173d57; padding:5px; }
          #calibrationWindow QMenu::item { padding:6px 20px; }
          #calibrationWindow QMenu::item:selected { background:#d9f0f1; }
          #console { background:#122433; color:#dcf0f3; padding:6px; }
        )");
    auto* v = new QVBoxLayout(this);
    auto* split = new QSplitter(Qt::Vertical);
    v->addWidget(split);
    form = new QWidget;
    split->addWidget(form);
    auto* top = new QVBoxLayout(form);
    top->setContentsMargins(0, 0, 0, 0);
    controls(top);
    log = new QPlainTextEdit;
    log->setReadOnly(true);
    log->setMaximumBlockCount(4000);
    log->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    log->setObjectName("console");
    split->addWidget(log);
    split->setCollapsible(0, false);
    split->setSizes({630, 185});
    auto* r = line(v);
    status = new QLabel("Ready");
    status->setTextFormat(Qt::PlainText);
    status->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    status->setMinimumWidth(150);
    r->addWidget(status, 2);
    busy = new QProgressBar;
    busy->hide();
    r->addWidget(busy, 1);
    time = new QLabel;
    r->addWidget(time);
    r->addStretch();
    auto* wrap = new QCheckBox("Wrap");
    wrap->hide();
    wrap->setChecked(true);
    r->addWidget(wrap);
    connect(wrap, &QCheckBox::toggled, this, [this](bool on)
            { log->setLineWrapMode(on ? QPlainTextEdit::WidgetWidth : QPlainTextEdit::NoWrap); });
    auto* toggle = showLog = new QCheckBox("Log");
    log->hide();
    connect(toggle, &QCheckBox::toggled, wrap, &QWidget::setVisible);
    r->addWidget(toggle);
    connect(toggle, &QCheckBox::toggled, log, &QWidget::setVisible);
    for (int i = 0; i < tabs->count(); ++i)
    {
      auto* shortcut = new QShortcut(QKeySequence("Ctrl+" + QString::number(i + 1)), this);
      connect(shortcut, &QShortcut::activated, this,
              [this, i]
              {
                if (!job)
                  tabs->setCurrentIndex(i);
              });
    }
    auto* actions = menu(r, "Log actions");
    auto* logActions = actions->parentWidget();
    logActions->hide();
    connect(toggle, &QCheckBox::toggled, logActions, &QWidget::setVisible);
    actions->addAction("Copy log", this, [this] { QApplication::clipboard()->setText(log->toPlainText()); });
    actions->addAction("Clear log", this, [this] { log->clear(); });
    stop = button("Stop",
                  [this]
                  {
                    if (job)
                      job->requestInterruption();
                    stop->setEnabled(false);
                  });
    stop->hide();
    r->addWidget(stop);
    connect(&timer, &QTimer::timeout, this,
            [this] { time->setText(durationText(elapsed.elapsed() / 1000)); });

    resetDefaults();
    QSettings settings("Athena", "AthenaCalibration");
    for (QString k : {"target", "imu", "config"})
      set(k, settings.value("Calibration/" + k, value(k)).toString());
    resize(QSize(1220, 875).boundedTo(QGuiApplication::primaryScreen()->availableGeometry().size() * .93));
    note("Native calibration engine ready.");
    if (!file.isEmpty())
      QTimer::singleShot(0, this, [=] { load(file); });
  }
  ~Window() override
  {
    delete job;
    panel->setReport(nullptr, {});
  }
};
} // namespace
void openWindow(const QString& mcap)
{
  auto* window = new Window(mcap);
  window->show();
}
} // namespace calibration
