#include "calibration_feature.h"
#if ATHENA_ENABLE_VIO_CALIBRATION
#include "calibration/launcher.h"
#include "athena_version.h"
#endif
#include "ulog_viewer_window.h"

#include "continuity_panel.h"
#include "mcap_loader.h"
#include "vio_health_panel.h"
#include "mcap_camera_panel.h"
#include "mcap_parser.h"
#include "screen_scaling.h"
#include "ulog_plot_grid.h"
#include "ulog_plot_tabs.h"
#include "ulog_map_widget.h"
#include "ulog_replay_panel.h"
#include "log_report.h"
#include "ulog_decrypt.h"
#include "log_csv_export.h"
#include "log_batch_report.h"
#include "math_constants.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QSplitter>
#include <QTabBar>
#include <QTabWidget>
#include <QTableWidget>
#include <QHeaderView>
#include <QPushButton>
#include <QLabel>
#include <QLineEdit>
#include <QFileDialog>
#include <QMessageBox>
#include <QFile>
#include <QFileInfo>
#include <QMimeData>
#include <QPainter>
#include <QSignalBlocker>
#include <QApplication>
#include <QMouseEvent>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QCryptographicHash>
#include <QDateTime>
#include <QInputDialog>
#include <QProgressDialog>
#include <QDir>
#include <QRadioButton>
#include <QSpinBox>
#include <QStyledItemDelegate>
#include <QSettings>
#include <QTextBrowser>
#include <QTimer>
#include <QToolButton>
#include <QDrag>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QMessageBox>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace
{
enum
{
  kLogColumnTime = 0,
  kLogColumnLevel,
  kLogColumnMessage,
};

// The Open button while an encrypted log is open. Only the colours are
// set, so the button keeps the platform's own shape and metrics; a plain
// log clears the sheet and gets the stock look back.
QString encryptedOpenButtonStyle()
{
  return "QPushButton { background-color: #2e8b2e; color: #ffffff; }"
         "QPushButton:hover { background-color: #37a337; }"
         "QPushButton:pressed { background-color: #256f25; }";
}

// Integer parameters print without a decimal point, floats with enough
// digits to round-trip a single-precision value (as QGC does).
QString formatParamValue(const LogSource::Parameter& param)
{
  if (param.type == "float")
  {
    return QString::number(param.value, 'g', 9);
  }
  return QString::number(static_cast<qlonglong>(param.value));
}

// A log's timestamps are absolute when they are UNIX microseconds rather
// than microseconds since boot: telemetry logs record wall-clock time, so
// a message's "time" comes out as 1756652424.205, which is a date and not
// a number anyone can read as one. Anything at or past 2000-01-01 has to
// be wall clock - no autopilot has been running for 30 years.
constexpr uint64_t kAbsoluteTimeThresholdUSecs = 946684800ULL * 1000000ULL;

bool isAbsoluteTime(uint64_t timestampUSecs)
{
  return timestampUSecs >= kAbsoluteTimeThresholdUSecs;
}

// Curves are identified by "<topic><field>", where the parser's field
// names already start with '/' (e.g. "battery_status" + "/voltage_v").
constexpr int kRoleCurveName = Qt::UserRole + 1;

// Editors for the folder-plot chooser's two columns.
//
// Editability is a property of a whole row in QTreeWidget, so the column
// that must not be edited (the signal names) is protected by a delegate
// that refuses to make an editor, and the one that must be gets a spin
// box. Without the first, clicking a message name would let it be
// renamed, which would then no longer match anything in the log.
class NoEditDelegate : public QStyledItemDelegate
{
public:
  using QStyledItemDelegate::QStyledItemDelegate;
  QWidget* createEditor(QWidget*, const QStyleOptionViewItem&, const QModelIndex&) const override
  {
    return nullptr;
  }
};

// A figure number, edited in place. The value is kept as the cell's text
// rather than as an int, because a message row whose signals are spread
// over several figures has to be able to say so.
class FigureNumberDelegate : public QStyledItemDelegate
{
public:
  using QStyledItemDelegate::QStyledItemDelegate;

  QWidget* createEditor(QWidget* parent, const QStyleOptionViewItem&, const QModelIndex&) const override
  {
    auto* spin = new QSpinBox(parent);
    spin->setRange(1, 99);
    return spin;
  }

  void setEditorData(QWidget* editor, const QModelIndex& index) const override
  {
    auto* spin = qobject_cast<QSpinBox*>(editor);
    // "1, 4" (a message split across figures) opens on the first of them.
    const int current = index.data(Qt::DisplayRole).toString().section(',', 0, 0).trimmed().toInt();
    spin->setValue(current > 0 ? current : 1);
  }

  void setModelData(QWidget* editor, QAbstractItemModel* model, const QModelIndex& index) const override
  {
    auto* spin = qobject_cast<QSpinBox*>(editor);
    spin->interpretText();
    model->setData(index, QString::number(spin->value()), Qt::DisplayRole);
  }
};

// Passphrase for the hidden Analysis tab, stored as a SHA-256 digest so
// the word itself is not sitting in the binary for `strings` to find.
// This gates a tab, it is not security: anyone with the binary can patch
// the check out.
const char* const kAnalysisUnlockHash = "5dbfe72ef778b723fa50b8426484ff515ddde9d2defe2f75ae0fc575ae7d993f";

// Password for exporting a decrypted PX4 log as a standard .ulg (SHA-256).
const char* const kDecryptExportHash = "9af15b336e6a9619928537df30b2e6a2376569fcf9d7e773eccede65606529a0";
}  // namespace

// ---------------------------------------------------------------------
// ULogCurveTree
// ---------------------------------------------------------------------

ULogCurveTree::ULogCurveTree(QWidget* parent) : QTreeWidget(parent)
{
  setDragEnabled(true);
  setDragDropMode(QAbstractItemView::DragOnly);
  setSelectionMode(QAbstractItemView::ExtendedSelection);
}

void ULogCurveTree::mousePressEvent(QMouseEvent* event)
{
  // Remember which button started the gesture; the right button means
  // "make an XY plot out of the two selected curves".
  _xyDrag = (event->button() == Qt::RightButton);
  if (event->button() == Qt::RightButton)
  {
    // Qt only initiates drags for the left button, so drive it manually
    // after letting the press update the selection.
    QTreeWidget::mousePressEvent(event);
    if (selectedItems().size() >= 1)
    {
      startDrag(Qt::CopyAction);
    }
    return;
  }
  QTreeWidget::mousePressEvent(event);
}

void ULogCurveTree::startDrag(Qt::DropActions supportedActions)
{
  if (!_xyDrag)
  {
    QTreeWidget::startDrag(supportedActions);
    return;
  }

  QStringList names;
  for (QTreeWidgetItem* item : selectedItems())
  {
    const QString n = item->data(0, kRoleCurveName).toString();
    if (!n.isEmpty())
    {
      names.append(n);
    }
  }
  _xyDrag = false;

  if (names.size() != 2)
  {
    if (!names.isEmpty())
    {
      QMessageBox::information(this, "XY plot",
                                "To create an XY curve, select exactly two timeseries "
                                "and drag them with the RIGHT mouse button.\n\n"
                                "The first is the X axis, the second the Y axis.");
    }
    return;
  }

  auto* mime = new QMimeData;
  mime->setData(ulogXYMimeType(), names.join('\n').toUtf8());

  auto* drag = new QDrag(this);
  drag->setMimeData(mime);

  // "XY" drag cursor, as PlotJuggler shows for this gesture.
  QPixmap cursor(80, 30);
  cursor.fill(Qt::transparent);
  QPainter painter(&cursor);
  painter.setFont(QFont("Arial", 14));
  painter.setPen(palette().color(QPalette::WindowText));
  painter.drawText(QRect(0, 0, 80, 30), Qt::AlignCenter, "XY");
  painter.end();
  drag->setDragCursor(cursor, Qt::CopyAction);

  drag->exec(Qt::CopyAction);
}

#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
QMimeData* ULogCurveTree::mimeData(const QList<QTreeWidgetItem*>& items) const
#else
QMimeData* ULogCurveTree::mimeData(const QList<QTreeWidgetItem*> items) const
#endif
{
  QStringList names;
  for (QTreeWidgetItem* item : items)
  {
    const QString name = item->data(0, kRoleCurveName).toString();
    if (!name.isEmpty())
    {
      names.append(name);  // topic rows carry no curve name, so are skipped
    }
  }
  if (names.isEmpty())
  {
    return nullptr;
  }

  auto* mime = new QMimeData;
  mime->setData(ulogCurveMimeType(), names.join('\n').toUtf8());
  return mime;
}

// ---------------------------------------------------------------------
// ULogViewerWindow
// ---------------------------------------------------------------------

ULogViewerWindow::ULogViewerWindow(QWidget* parent) : QWidget(parent)
{
  setWindowTitle("Log Viewer - ULog / DataFlash / TLog / MCAP");
  setWindowFlag(Qt::Window);

  auto* outerLayout = new QVBoxLayout(this);

  auto* topRow = new QHBoxLayout;
  _openButton = new QPushButton("Open Log File...", this);
  connect(_openButton, &QPushButton::clicked, this, &ULogViewerWindow::onOpenFileClicked);
  topRow->addWidget(_openButton);
  _showVideo = new QCheckBox("Show video", this);
  _showVideo->setObjectName("showCameraVideo");
  _showVideo->setToolTip("Show or hide the camera panel below the plots");
  _showVideo->hide();
  topRow->addWidget(_showVideo);
#if ATHENA_ENABLE_VIO_CALIBRATION
  auto* calibrate = new QPushButton("Calibrate…", this);
  _calibrationButton = calibrate;
  calibrate->setObjectName("mcapCalibration");
  calibrate->hide();
  calibrate->setToolTip("Open the current MCAP in VIO Calibration");
  connect(&calibration::Launcher::instance(), &calibration::Launcher::unlocked, this, [this] {
    _calibrationButton->setVisible(_parser && _sourceFormat == "MCAP" &&
                                   !static_cast<const McapParser*>(_parser.get())->incomplete());
  });
  connect(calibrate, &QPushButton::clicked, this, [this] {
    if (_parser && _sourceFormat == "MCAP")
      calibration::Launcher::instance().open(_loadedPath);
  });
  topRow->addWidget(calibrate);
#endif
  _showHealth = new QCheckBox("VIO health", this);
  _showHealth->setObjectName("showVioHealth");
  _showHealth->setToolTip("Follow the MCAP playhead with VIO, stereo and filter diagnostics");
  _showHealth->hide();
  topRow->addWidget(_showHealth);

  // Next to Open rather than buried in the Plot tab: exporting is
  // something done to the whole log, and it has to be reachable from
  // whichever tab is open.
  _exportCsvButton = new QPushButton("Export CSV...", this);
  _exportCsvButton->setToolTip("Write the log's messages out as CSV - one file per message,\n"
                               "all of them in a folder named after the log.");
  _exportCsvButton->setEnabled(false);
  connect(_exportCsvButton, &QPushButton::clicked, this, &ULogViewerWindow::onExportCsvClicked);
  topRow->addWidget(_exportCsvButton);

  // Batch plotting: the signals picked in the Plot tab's list, drawn for
  // every log in a folder, into one PDF. It needs a selection rather than
  // a loaded log, so it stays enabled - what to do about an empty
  // selection is explained when it is pressed, which is more use than a
  // button that is greyed out for a reason nobody can see.
  _exportFolderButton = new QPushButton("Plot Folder to PDF...", this);
  _exportFolderButton->setToolTip("Plot the signals selected in the Plot tab's list for every log in a\n"
                                  "folder, into one PDF - a heading per file, a figure per message.");
  connect(_exportFolderButton, &QPushButton::clicked, this, &ULogViewerWindow::onExportFolderPlotsClicked);
  topRow->addWidget(_exportFolderButton);

  _fileLabel = new QLabel("No file loaded.", this);
  _fileLabel->installEventFilter(this);  // hidden Properties tab - eventFilter()
  topRow->addWidget(_fileLabel, /*stretch=*/1);
#if ATHENA_ENABLE_VIO_CALIBRATION
  // A directly opened MCAP has no Vehicle Inspector header.
  if (!parent)
  {
    auto* version = new QLabel(QLatin1String(ATHENA_VERSION), this);
    version->setObjectName("subtleBadge");
    calibration::Launcher::instance().watchVersion(version, this);
    topRow->addWidget(version);
  }
#endif
  outerLayout->addLayout(topRow);

  auto* tabs = new QTabWidget(this);
  _tabs = tabs;
  outerLayout->addWidget(tabs, /*stretch=*/1);

  // --- Plot tab -----------------------------------------------------
  auto* plotTab = new QWidget(tabs);
  auto* plotLayout = new QVBoxLayout(plotTab);
  plotLayout->setContentsMargins(4, 4, 4, 4);

  auto* splitter = new QSplitter(Qt::Horizontal, plotTab);
  plotLayout->addWidget(splitter, /*stretch=*/1);
  _plotPane = splitter;
  _plotHostLayout = plotLayout;

  auto* leftPane = new QWidget(splitter);
  auto* leftLayout = new QVBoxLayout(leftPane);
  leftLayout->setContentsMargins(0, 0, 0, 0);

  _curveSearch = new QLineEdit(leftPane);
  _curveSearch->setPlaceholderText("Filter curves...");
  _curveSearch->setClearButtonEnabled(true);
  connect(_curveSearch, &QLineEdit::textChanged, this, &ULogViewerWindow::onCurveSearchChanged);
  leftLayout->addWidget(_curveSearch);

  _curveTree = new ULogCurveTree(leftPane);
  _curveTree->setHeaderLabels({ "Timeseries" });
  _curveTree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  connect(_curveTree, &QTreeWidget::itemDoubleClicked, this, &ULogViewerWindow::onCurveActivated);
  leftLayout->addWidget(_curveTree, /*stretch=*/1);

  leftLayout->addWidget(new QLabel("Drag onto a plot, or double-click to add\n"
                                    "to the highlighted plot.",
                                    leftPane));
  splitter->addWidget(leftPane);

  auto* rightPane = new QWidget(splitter);
  auto* rightLayout = new QVBoxLayout(rightPane);
  rightLayout->setContentsMargins(0, 0, 0, 0);

  auto* plotToolbar = new QHBoxLayout;
  auto* splitHButton = new QPushButton("Split ⇢", rightPane);
  splitHButton->setToolTip("Split the selected plot horizontally");
  auto* splitVButton = new QPushButton("Split ⇡", rightPane);
  splitVButton->setToolTip("Split the selected plot vertically");
  auto* fitButton = new QPushButton("Zoom to Fit", rightPane);
  fitButton->setToolTip("Fit all plots in this tab. Time plots share the full time range.");
  auto* clearButton = new QPushButton("Clear All Curves", rightPane);
  auto* normButton = new QPushButton(QString("Norm %1v%1").arg(QChar(ushort(0x2016))), rightPane);
  normButton->setToolTip("Select two or more timeseries on the left, then add their\n"
                         "Euclidean norm sqrt(a² + b² + ...) as one curve -\n"
                         "vx/vy/vz becomes ground speed, a gyro triple its total rate.");
  connect(normButton, &QPushButton::clicked, this, &ULogViewerWindow::onPlotNormClicked);
  auto* sumButton = new QPushButton(QString("Sum %1").arg(QChar(ushort(0x03A3))), rightPane);
  sumButton->setToolTip("Select two or more timeseries on the left, then add their\n"
                        "sum a + b + ... as one curve - four motor outputs become the\n"
                        "total commanded, two battery currents the current drawn between\n"
                        "them.");
  connect(sumButton, &QPushButton::clicked, this, &ULogViewerWindow::onPlotSumClicked);
  auto* atan2Button = new QPushButton(QString("atan2 %1").arg(QChar(ushort(0x2220))), rightPane);
  atan2Button->setToolTip("Select two timeseries on the left, then add atan2(y, x) as one\n"
                          "curve - vy/vx becomes course over ground, a magnetometer's\n"
                          "y/x its heading.\n\n"
                          "Which is y and which is x is asked for, since swapping them\n"
                          "turns the angle through 90 degrees.");
  connect(atan2Button, &QPushButton::clicked, this, &ULogViewerWindow::onPlotAtan2Clicked);

  auto* plot3DButton = new QPushButton("3D Plot", rightPane);
  plot3DButton->setToolTip("Select exactly three timeseries on the left, then plot them\n"
                           "against each other in a rotatable 3D view - a magnetometer's\n"
                           "x/y/z traces its calibration sphere.\n\n"
                           "The axes follow the order they appear in the list.");
  connect(plot3DButton, &QPushButton::clicked, this, &ULogViewerWindow::onPlot3DClicked);

  auto* hoverValuesCheck = new QCheckBox("Values on hover", rightPane);
  hoverValuesCheck->setChecked(ULogPlotWidget::valueTooltipDefault());
  hoverValuesCheck->setToolTip("Show each curve's name and its value beside the cursor\n"
                               "while the mouse is over a plot.");
  connect(hoverValuesCheck, &QCheckBox::toggled, this, [this](bool on) {
    // The default steers every plot made later (a split, a restored
    // layout); this call updates the ones already on screen.
    ULogPlotWidget::setValueTooltipDefault(on);
    for (int i = 0; i < _plotTabs->tabCount(); ++i)
    {
      if (ULogPlotGrid* grid = _plotTabs->gridAt(i))
      {
        for (ULogPlotWidget* plot : grid->plots())
        {
          plot->setValueTooltipEnabled(on);
        }
      }
    }
  });

  plotToolbar->addWidget(splitHButton);
  plotToolbar->addWidget(splitVButton);
  plotToolbar->addWidget(fitButton);
  plotToolbar->addWidget(normButton);
  plotToolbar->addWidget(sumButton);
  plotToolbar->addWidget(atan2Button);
  plotToolbar->addWidget(plot3DButton);
  plotToolbar->addWidget(clearButton);
  plotToolbar->addWidget(hoverValuesCheck);

  _curveNoticeLabel = new QLabel(rightPane);
  _curveNoticeLabel->setStyleSheet("color: #d8a13a;");
  _curveNoticeLabel->hide();
  plotToolbar->addWidget(_curveNoticeLabel);
  plotToolbar->addStretch();

  auto* saveLayoutButton = new QPushButton("Save Layout...", rightPane);
  saveLayoutButton->setToolTip("Save the tabs, tiling, curves and filters to a file");
  connect(saveLayoutButton, &QPushButton::clicked, this, &ULogViewerWindow::onSaveLayoutClicked);
  plotToolbar->addWidget(saveLayoutButton);

  auto* loadLayoutButton = new QPushButton("Load Layout...", rightPane);
  loadLayoutButton->setToolTip("Restore a previously saved plot layout");
  connect(loadLayoutButton, &QPushButton::clicked, this, &ULogViewerWindow::onLoadLayoutClicked);
  plotToolbar->addWidget(loadLayoutButton);
  rightLayout->addLayout(plotToolbar);

  _health = new VioHealthPanel(rightPane);
  rightLayout->addWidget(_health);
  auto* timeline = new QSplitter(Qt::Vertical, rightPane);
  timeline->setChildrenCollapsible(false);
  _plotTabs = new ULogPlotTabs(timeline);
#if !defined(Q_OS_ANDROID) && !defined(Q_OS_IOS)
  setupVioReplay(topRow, rightLayout);
#endif
  _cameras = new McapCameraPanel(timeline);
  timeline->addWidget(_plotTabs);
  timeline->addWidget(_cameras);
  timeline->setSizes({390, 250});
  rightLayout->addWidget(timeline, /*stretch=*/1);
  auto updatePanels = [this] {
    _health->setVisible(_showHealth->isChecked());
    _cameras->setPanels(_showVideo->isChecked(), _showHealth->isChecked() || !_vioRuns.empty());
    if (_showHealth->isChecked())
      _health->setTime(_cameras->presentedTime());
  };
  connect(_showVideo, &QCheckBox::toggled, this, updatePanels);
  connect(_showHealth, &QCheckBox::toggled, this, updatePanels);
  connect(_cameras, &McapCameraPanel::hideRequested, this, [this] { _showVideo->setChecked(false); });
  connect(_plotTabs, &ULogPlotTabs::timeSelected, _cameras, &McapCameraPanel::plotTime);
  connect(_cameras, &McapCameraPanel::timeChanged, this, [this](double seconds, bool visible) {
    if (visible && _showHealth->isChecked())
      _health->setTime(seconds);
    for (int i = 0; i < _plotTabs->tabCount(); ++i)
    {
      if (auto* grid = _plotTabs->gridAt(i))
        for (auto* plot : grid->plots())
        {
          plot->setReplayMarker(seconds, visible);
          if (!plot->isXYPlot())
            plot->setTrackerTime(seconds, visible);
        }
    }
  });

  splitter->addWidget(rightPane);
  splitter->setStretchFactor(0, 0);
  splitter->setStretchFactor(1, 1);
  splitter->setSizes({ 320, 960 });

  connect(splitHButton, &QPushButton::clicked, this, [this]() {
    if (auto* p = _plotTabs->activePlot())
    {
      emit p->splitRequested(Qt::Horizontal);
    }
  });
  connect(splitVButton, &QPushButton::clicked, this, [this]() {
    if (auto* p = _plotTabs->activePlot())
    {
      emit p->splitRequested(Qt::Vertical);
    }
  });
  connect(fitButton, &QPushButton::clicked, this, [this]() {
    if (auto* g = _plotTabs->currentGrid())
    {
      g->zoomAllToFit();
    }
  });
  connect(clearButton, &QPushButton::clicked, this, [this]() {
    if (auto* g = _plotTabs->currentGrid())
    {
      g->clearAllCurves();
    }
  });

  connect(_plotTabs, &ULogPlotTabs::curvesDropped, this,
          [this](ULogPlotWidget* target, const QStringList& names) { addCurvesToPlot(target, names); });
  connect(_plotTabs, &ULogPlotTabs::xyCurveDropped, this,
          [this](ULogPlotWidget* target, const QStringList& names) { addXYCurveToPlot(target, names); });

  // Shown in the pane's place while it is being displayed under the
  // replay - an empty tab with no explanation is worse than the sentence
  // that explains it.
  _plotMovedLabel = new QLabel("The plots are shown under the replay.\n"
                                "Turn off \"Show plots\" in Replay Preferences to bring them back here.",
                                plotTab);
  _plotMovedLabel->setAlignment(Qt::AlignCenter);
  _plotMovedLabel->setWordWrap(true);
  _plotMovedLabel->hide();
  plotLayout->addWidget(_plotMovedLabel, /*stretch=*/1);

  tabs->addTab(plotTab, "Plot");

  // --- Trajectory tab -----------------------------------------------
  auto* mapTab = new QWidget(tabs);
  auto* mapLayout = new QVBoxLayout(mapTab);

  auto* mapToolbar = new QHBoxLayout;
  mapToolbar->addWidget(new QLabel("Map:", mapTab));
  _mapSourceCombo = new QComboBox(mapTab);
  for (int i = ULogMapWidget::GoogleHybrid; i <= ULogMapWidget::AMapSatellite; ++i)
  {
    _mapSourceCombo->addItem(ULogMapWidget::mapSourceName(static_cast<ULogMapWidget::MapSource>(i)), i);
  }
  connect(_mapSourceCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          &ULogViewerWindow::onMapSourceChanged);
  mapToolbar->addWidget(_mapSourceCombo);

  auto* fitTrackButton = new QPushButton("Zoom to Track", mapTab);
  connect(fitTrackButton, &QPushButton::clicked, this, [this]() { _map->zoomToTrack(); });
  mapToolbar->addWidget(fitTrackButton);

  auto* measureButton = new QPushButton("Measure", mapTab);
  measureButton->setCheckable(true);
  measureButton->setToolTip("Click the map to lay out a path: each leg is labelled with its length,\n"
                            "and from three points on, the enclosed area is measured too.\n"
                            "Double-click finishes it; the next click starts a new one.\n"
                            "Right-click or Backspace undoes a point, Esc clears it.\n"
                            "Dragging still pans the map.");
  mapToolbar->addWidget(measureButton);

  auto* coordButton = new QPushButton("Coordinates", mapTab);
  coordButton->setCheckable(true);
  coordButton->setToolTip("Click the map to read out a position in WGS-84, the datum the log records.\n"
                          "Clicking on the flight path reads that logged fix, with its time and altitude.\n"
                          "Double-click copies the coordinates, right-click clears the pin, Esc leaves.");
  mapToolbar->addWidget(coordButton);

  _trackInfoLabel = new QLabel("No GPS track loaded.", mapTab);
  mapToolbar->addWidget(_trackInfoLabel, /*stretch=*/1);
  mapLayout->addLayout(mapToolbar);

  _map = new ULogMapWidget(mapTab);
  connect(measureButton, &QPushButton::toggled, _map, &ULogMapWidget::setMeasureMode);
  // Esc on the map turns the tool off; the button has to follow it back up.
  connect(_map, &ULogMapWidget::measureModeChanged, measureButton, &QPushButton::setChecked);
  connect(coordButton, &QPushButton::toggled, _map, &ULogMapWidget::setPointInfoMode);
  connect(_map, &ULogMapWidget::pointInfoModeChanged, coordButton, &QPushButton::setChecked);
  mapLayout->addWidget(_map, /*stretch=*/1);
  tabs->addTab(mapTab, "Trajectory");

  // --- Replay tab ---------------------------------------------------
  _replayPanel = new ULogReplayPanel(tabs);
  // Scrubbing the replay drags the plots' shared time tracker with it, so
  // the curves read out the same instant the model is showing.
  connect(_replayPanel, &ULogReplayPanel::timeChanged, this, [this](double seconds) {
    // Every tab, not just the visible one: switching tabs mid-replay
    // should not leave the marker behind.
    for (int i = 0; i < _plotTabs->tabCount(); ++i)
    {
      if (ULogPlotGrid* grid = _plotTabs->gridAt(i))
      {
        for (ULogPlotWidget* plot : grid->plots())
        {
          plot->setReplayMarker(seconds, true);
        }
      }
    }
  });
  connect(_replayPanel, &ULogReplayPanel::plotAreaRequested, this, &ULogViewerWindow::setPlotsUnderReplay);
  tabs->addTab(_replayPanel, "Replay");

  // --- Analysis tab (hidden until unlocked - see eventFilter()) -----
  auto* analysisTab = new QWidget(this);
  _analysisTab = analysisTab;
  analysisTab->hide();
  auto* analysisLayout = new QVBoxLayout(analysisTab);

  auto* analysisToolbar = new QHBoxLayout;
  _exportReportButton = new QPushButton("Export PDF Report...", analysisTab);
  _exportReportButton->setEnabled(false);
  connect(_exportReportButton, &QPushButton::clicked, this, &ULogViewerWindow::onExportReportClicked);
  analysisToolbar->addWidget(_exportReportButton);
  _exportWordButton = new QPushButton("Export Word Report...", analysisTab);
  _exportWordButton->setToolTip("Export the same report as an editable .docx document.");
  _exportWordButton->setEnabled(false);
  connect(_exportWordButton, &QPushButton::clicked, this, &ULogViewerWindow::onExportWordClicked);
  analysisToolbar->addWidget(_exportWordButton);
  _reportSummaryLabel = new QLabel("No log loaded.", analysisTab);
  analysisToolbar->addWidget(_reportSummaryLabel, /*stretch=*/1);
  analysisLayout->addLayout(analysisToolbar);

  _reportView = new QTextBrowser(analysisTab);
  _reportView->setOpenExternalLinks(false);
  analysisLayout->addWidget(_reportView, /*stretch=*/1);

  // The unlock gesture is on the "Replay" tab label itself, so the filter
  // goes on the tab bar - clicks inside the tab's contents (the map, the
  // transport bar) are ordinary interaction and must not count.
  tabs->tabBar()->installEventFilter(this);

  // --- Info tab -----------------------------------------------------
  auto* infoTab = new QWidget(tabs);
  auto* infoTabLayout = new QVBoxLayout(infoTab);
  _infoTable = new QTableWidget(0, 2, infoTab);
  _infoTable->setHorizontalHeaderLabels({ "Key", "Value" });
  _infoTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  _infoTable->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  _infoTable->verticalHeader()->setVisible(false);
  _infoTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
  _infoTable->viewport()->installEventFilter(this);  // hidden decrypted ULog export on sys_uuid
  infoTabLayout->addWidget(_infoTable);
  tabs->addTab(infoTab, "Info");

  // MCAP has its own Properties page. The existing flight parameter
  // page and its visibility setting are independent of the MCAP page.
  _continuity = new ContinuityPanel(this);
  _continuity->hide();

  // --- Properties tab (hidden until unlocked) -------------------------
  // Built up front but deliberately not added to the tab bar: it only
  // appears after the file-name label of a loaded log is clicked
  // kPropertiesUnlockClicks times (see eventFilter()).
  _paramTab = new QWidget(this);
  _paramTab->hide();
  auto* paramTabLayout = new QVBoxLayout(_paramTab);

  auto* paramToolbar = new QHBoxLayout;
  _paramSearch = new QLineEdit(_paramTab);
  _paramSearch->setPlaceholderText("Filter parameters...");
  _paramSearch->setClearButtonEnabled(true);
  connect(_paramSearch, &QLineEdit::textChanged, this, &ULogViewerWindow::onParamSearchChanged);
  paramToolbar->addWidget(_paramSearch, /*stretch=*/1);

  _paramCountLabel = new QLabel(QString(), _paramTab);
  paramToolbar->addWidget(_paramCountLabel);

  auto* exportParamsButton = new QPushButton("Export as Text...", _paramTab);
  exportParamsButton->setToolTip("Write every logged parameter and its value to a text file");
  connect(exportParamsButton, &QPushButton::clicked, this, &ULogViewerWindow::onExportParamsClicked);
  paramToolbar->addWidget(exportParamsButton);
  paramTabLayout->addLayout(paramToolbar);

  _paramTable = new QTableWidget(0, 3, _paramTab);
  _paramTable->setHorizontalHeaderLabels({ "Parameter", "Type", "Value" });
  _paramTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  _paramTable->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
  _paramTable->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
  _paramTable->verticalHeader()->setVisible(false);
  _paramTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
  _paramTable->setSelectionBehavior(QAbstractItemView::SelectRows);
  _paramTable->setSortingEnabled(true);
  paramTabLayout->addWidget(_paramTable);

  // --- Message Logs tab ---------------------------------------------
  auto* logsTab = new QWidget(tabs);
  auto* logsTabLayout = new QVBoxLayout(logsTab);
  _logSearch = new QLineEdit(logsTab);
  _logSearch->setPlaceholderText("Search messages...");
  _logSearch->setClearButtonEnabled(true);
  connect(_logSearch, &QLineEdit::textChanged, this, &ULogViewerWindow::onLogSearchChanged);
  logsTabLayout->addWidget(_logSearch);

  _logTable = new QTableWidget(0, 3, logsTab);
  _logTable->setHorizontalHeaderLabels({ "Time (s)", "Level", "Message" });
  _logTable->horizontalHeader()->setSectionResizeMode(kLogColumnTime, QHeaderView::ResizeToContents);
  _logTable->horizontalHeader()->setSectionResizeMode(kLogColumnLevel, QHeaderView::ResizeToContents);
  _logTable->horizontalHeader()->setSectionResizeMode(kLogColumnMessage, QHeaderView::Stretch);
  _logTable->verticalHeader()->setVisible(false);
  _logTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
  logsTabLayout->addWidget(_logTable);
  tabs->addTab(logsTab, "Message Logs");

  // Sized and scaled the way the main window is, rather than opened at a
  // fixed desktop size: the content is laid out at the size it needs and
  // scaled onto whatever the window actually is, so nothing is clipped at
  // the right or bottom and a small screen gets the whole viewer instead
  // of the top-left corner of it. Last in the constructor, because it
  // measures the layout - called before the panels exist, it would size
  // the window against an empty one. See screen_scaling.h.
  ScreenScaling::fitContentToWindow(this, 1280, 760);
}

void ULogViewerWindow::setPlotsUnderReplay(bool underReplay)
{
  if (underReplay)
  {
    // One plot area, moved rather than duplicated: the curves, tabs and
    // tiling are the same ones, so nothing has to be set up twice and the
    // two views cannot drift apart.
    _replayPanel->setPlotArea(_plotPane);
    _plotMovedLabel->show();
  }
  else
  {
    _replayPanel->setPlotArea(nullptr);
    _plotHostLayout->insertWidget(0, _plotPane, /*stretch=*/1);
    _plotPane->show();
    _plotMovedLabel->hide();
  }
}

void ULogViewerWindow::onOpenFileClicked()
{
  const QString path =
      QFileDialog::getOpenFileName(this, "Open log file", QString(),
                                   "Flight logs (*.ulg *.bin *.BIN *.tlog *.mcap *.MCAP);;MCAP (*.mcap *.MCAP);;PX4 ULog (*.ulg);;"
                                   "ArduPilot dataflash (*.bin *.BIN);;MAVLink telemetry (*.tlog);;All files (*)");
  if (path.isEmpty())
  {
    return;
  }
  loadFile(path);
}

QByteArray ULogViewerWindow::decryptLogFile(const QByteArray& fileBytes, const QString& path)
{
  // The key is the same for every log a given firmware build writes, so it
  // is asked for once and then reused - within the session, and across
  // sessions through the settings.
  QSettings settings("Athena", "Athena");
  const QString settingsName = "logDecryptionKey";

  // Our own builds' key first, so their logs open with no dialog at all;
  // then whatever a previous log needed. A log from a build with another
  // key falls through to the prompt.
  QByteArray vehicleDrone = ulogdecrypt::builtInVehicleDrone();
  if (!ulogdecrypt::vehicleDroneMatches(fileBytes, vehicleDrone))
  {
    vehicleDrone = _vehicleDrone;
  }
  if (!ulogdecrypt::vehicleDroneMatches(fileBytes, vehicleDrone))
  {
    vehicleDrone = ulogdecrypt::vehicleDroneFromPassphrase(settings.value(settingsName).toString());
  }

  QString error;
  QString lastEntered;
  while (!ulogdecrypt::vehicleDroneMatches(fileBytes, vehicleDrone))
  {
    bool accepted = false;
    const QString prompt =
        QString("%1 is an encrypted log.\n\n"
                "Enter the key the firmware was built with - the value of PX4_LOG_AES_KEY.\n"
                "Any text is a passphrase (hashed with SHA-256, as the firmware's build does);\n"
                "exactly 64 hex characters are taken as the raw 32 byte key.%2")
            .arg(QFileInfo(path).fileName())
            .arg(error.isEmpty() ? QString() : "\n\n" + error);
    // Pre-filled with the last attempt: a key that fails is usually a
    // typo in a long one, and retyping it from scratch invites another.
    const QString entered =
        QInputDialog::getText(this, "Encrypted Log", prompt, QLineEdit::Normal, lastEntered, &accepted);
    if (!accepted)
    {
      return QByteArray();
    }
    lastEntered = entered;

    vehicleDrone = ulogdecrypt::vehicleDroneFromPassphrase(entered);
    if (!ulogdecrypt::vehicleDroneMatches(fileBytes, vehicleDrone) && entered != entered.trimmed())
    {
      // Pasted keys often arrive with a trailing space or newline. The
      // passphrase is hashed as typed (that is what the build did), so
      // the trimmed form is only tried as a fallback - and only ever
      // accepted when the header's key check agrees with it.
      vehicleDrone = ulogdecrypt::vehicleDroneFromPassphrase(entered.trimmed());
    }
    error = QString("\"%1\" does not match this log - the key check in its header disagrees.").arg(entered);
  }

  QString decryptError;
  const QByteArray plain = ulogdecrypt::decrypt(fileBytes, vehicleDrone, &decryptError);
  if (plain.isEmpty())
  {
    QMessageBox::warning(this, "Decryption Failed", decryptError);
    return QByteArray();
  }

  _vehicleDrone = vehicleDrone;
  // Only one that had to be asked for is worth remembering; the built-in
  // one is already there next time.
  if (vehicleDrone != ulogdecrypt::builtInVehicleDrone())
  {
    settings.setValue(settingsName, QString::fromLatin1(vehicleDrone.toHex()));
  }
  return plain;
}

void ULogViewerWindow::loadFile(const QString& path, bool chooseTopics)
{
#if !defined(Q_OS_ANDROID) && !defined(Q_OS_IOS)
  if (_vioJob)
  {
    QMessageBox::information(this, "VIO Replay", "Stop the current replay before opening another recording.");
    return;
  }
#endif
  _cameras->pause();
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly))
  {
    QMessageBox::warning(this, "Open Failed", "Could not open file:\n" + path);
    return;
  }
  // Large MCAPs can exceed QByteArray limits. Finish the import before
  // retiring the previous log so cancellation leaves every plot intact.
  std::unique_ptr<LogSource> mcap;
  bool showHealth = false;
  if (McapParser::matches(file.peek(8)) || path.endsWith(".mcap", Qt::CaseInsensitive))
  {
    file.close();
    mcap = loadMcap(this, path, chooseTopics, showHealth);
    if (!mcap)
      return;
  }
  QByteArray bytes = mcap ? QByteArray() : file.readAll();

  // A log written by firmware built with PX4_LOG_AES_KEY is still called
  // .ulg but holds an AES-256-CTR stream; it is decrypted here so that
  // everything downstream sees an ordinary ULog.
  _fileWasEncrypted = !mcap && ulogdecrypt::isEncrypted(bytes.constData(), static_cast<size_t>(bytes.size()));
  if (_fileWasEncrypted)
  {
    bytes = decryptLogFile(bytes, path);
    if (bytes.isEmpty())
    {
      return;  // cancelled, or reported already
    }
  }

  QApplication::setOverrideCursor(Qt::WaitCursor);

  _fileBytes.assign(bytes.begin(), bytes.end());

  // MCAP imports have succeeded by this point. Preserve the tab and split
  // arrangement, but start every recording without curves or video.
  if (mcap)
  {
    for (int i = 0; i < _plotTabs->tabCount(); ++i)
      _plotTabs->gridAt(i)->clearAllCurves();
    for (const auto& open : _plot3DViews)
      if (open.window)
        open.window->close();
    _plot3DViews.clear();
  }
  _continuity->setReport(nullptr, {});
  if (_tabs->indexOf(_continuity) >= 0)
    _tabs->removeTab(_tabs->indexOf(_continuity));
  if (_tabs->indexOf(_paramTab) >= 0)
    _tabs->setTabVisible(_tabs->indexOf(_paramTab), !mcap);
#if !defined(Q_OS_ANDROID) && !defined(Q_OS_IOS)
  resetVioReplay();
#endif
  _showHealth->setChecked(false);
  _showHealth->hide();
#if ATHENA_ENABLE_VIO_CALIBRATION
  _calibrationButton->hide();
#endif
  _health->setLog(nullptr, 0);
  _showVideo->setChecked(false);
  _showVideo->hide();
  _cameras->setLog(nullptr, {}, 0);
  const QJsonArray previousLayout = captureLayout(/*carryOver=*/true);
  _plotTabs->resetToSingleTab();
  _curveCache.clear();
  _curveTree->clear();
  _computedTopicItem = nullptr;  // owned by the tree, deleted with it
  _infoTable->setRowCount(0);
  _paramTable->setRowCount(0);
  _paramSearch->clear();
  _fileLabelClicks = 0;
  _sysUuidClicks = 0;
  _lastSysUuidClickMs = 0;
  _logTable->setRowCount(0);
  _map->clearTrack();
  _trackInfoLabel->setText("No GPS track loaded.");
  _replayPanel->setTrack(nullptr);
  _replayTrack.clear();
  _reportView->clear();
  _report = loganalysis::Report();
  _exportReportButton->setEnabled(false);
  _exportWordButton->setEnabled(false);
  _reportSummaryLabel->setText("No log loaded.");

  // The format is decided by the file's magic bytes rather than its
  // extension - ArduPilot logs come off the SD card as .BIN, but also as
  // .bin/.log copies, and a mis-named file should still open.
  const bool isDataflash = !mcap && DataflashParser::looksLikeDataflash(_fileBytes.data(), _fileBytes.size());
  // A telemetry log has no magic number - it starts with a timestamp - so
  // it is recognised by that timestamp being a plausible one followed by a
  // MAVLink start byte.
  const bool isTelemetry = !mcap && !isDataflash && TlogParser::looksLikeTlog(_fileBytes.data(), _fileBytes.size());
  _sourceFormat = mcap ? "MCAP" : isDataflash ? "dataflash" : (isTelemetry ? "telemetry" : "ULog");
  try
  {
    // parseData=true: the Plot tab needs the actual timeseries. The
    // expensive part of a large log was never parsing (~60ms for 25MB)
    // but drawing every sample - see ULogPlotWidget::decimate().
    if (mcap)
    {
      _parser = std::move(mcap);
    }
    else if (isDataflash)
    {
      _parser = std::make_unique<DataflashParser>(_fileBytes.data(), _fileBytes.size(), /*parseData=*/true);
    }
    else if (isTelemetry)
    {
      _parser = std::make_unique<TlogParser>(_fileBytes.data(), _fileBytes.size());
    }
    else
    {
      ULogParser::DataStream stream(_fileBytes.data(), _fileBytes.size());
      _parser = std::make_unique<ULogParser>(stream, /*parseData=*/true);
    }
  }
  catch (const std::exception& e)
  {
    QApplication::restoreOverrideCursor();
    _parser.reset();
    _fileBytes.clear();
    // The plots were torn down before the load; put the arrangement back
    // so a file that fails to open does not also cost the user their
    // layout. The curves cannot be resolved without a log, so the plots
    // come back empty.
    applyLayout(previousLayout, /*refit=*/false);
    QMessageBox::warning(this, "Parse Failed",
                         QString("Failed to parse %1 file:\n%2")
                             .arg(_sourceFormat)
                             .arg(e.what()));
    _fileLabel->setText("No file loaded.");
    _fileLabel->setToolTip({});
    _loadedPath.clear();
    _exportCsvButton->setEnabled(false);
    _fileWasEncrypted = false;
    _openButton->setStyleSheet(QString());
    _openButton->setToolTip(QString());
    // No log is open, so no 3D window can be showing one.
    refresh3DViews();
    return;
  }

  // Common time origin across all topics, so separate plots line up.
  _logStartUsec = 0.0;
  bool haveStart = false;
  for (const auto& [topicName, ts] : _parser->timeseries())
  {
    (void)topicName;
    if (ts.timestamps.empty())
    {
      continue;
    }
    const double first = static_cast<double>(ts.timestamps.front());
    if (!haveStart || first < _logStartUsec)
    {
      _logStartUsec = first;
      haveStart = true;
    }
  }

  if (!haveStart)
  {
    uint64_t first = _parser->recordedStartUsec();
    if (first == 0)
    {
      for (const auto& message : _parser->logs())
      {
        if (message.timestamp != 0 && (first == 0 || message.timestamp < first))
        {
          first = message.timestamp;
        }
      }
    }
    _logStartUsec = static_cast<double>(first);
  }

  // Built before the tabs are populated: the Trajectory map draws the
  // fixes it collects, and the Replay tab plays them back.
  _replayTrack.build(*_parser, _logStartUsec);
  _replayPanel->setTrack(&_replayTrack);

  _fileLabel->setText(QFileInfo(path).fileName());
  _fileLabel->setToolTip({});
  _loadedPath = path;
  _exportCsvButton->setEnabled(true);
  // The button goes green while an encrypted log is open: nothing else on
  // screen distinguishes one from a plain .ulg once it is decrypted, and
  // which logs a build is protecting is worth seeing at a glance.
  _openButton->setStyleSheet(_fileWasEncrypted ? encryptedOpenButtonStyle() : QString());
  _openButton->setToolTip(_fileWasEncrypted ? "This log was encrypted (AES-256-CTR) and was decrypted on open."
                                            : QString());
  _curveSearch->clear();
  populateCurveTree();
  if (_sourceFormat != "MCAP")
    restoreComputedCurves();
  applyLayout(previousLayout, /*refit=*/true);
  if (_sourceFormat == "MCAP")
  {
    if (_replayPanel->showsPlots())
      setPlotsUnderReplay(false);
    _tabs->setCurrentIndex(0);
    const auto* recording = static_cast<const McapParser*>(_parser.get());
    if (recording->incomplete())
    {
      _fileLabel->setText("Incomplete  ·  " + QFileInfo(path).fileName());
      _fileLabel->setToolTip("Read-only recovery. The recording may end early. See Info for details.");
    }
    _cameras->setLog(recording, path, quint64(_logStartUsec));
    _showVideo->setVisible(_cameras->available());
    _health->setLog(recording, quint64(_logStartUsec));
    _showHealth->show();
    if (_vioRun)
      _vioRun->setVisible(!recording->incomplete());
#if ATHENA_ENABLE_VIO_CALIBRATION
    _calibrationButton->setVisible(!recording->incomplete() && calibration::Launcher::instance().isUnlocked());
#endif
    _showHealth->setChecked(showHealth);
  }
  refresh3DViews();
  populateInfo();
  populateParameters();
  populateLogs();
  populateTrajectory();
  populateAnalysis();

  QApplication::restoreOverrideCursor();
}

void ULogViewerWindow::populateCurveTree()
{
  if (!_parser)
  {
    return;
  }

  const QSignalBlocker blocker(_curveTree);

  for (const auto& [topicName, ts] : _parser->timeseries())
  {
    if (ts.data.empty())
    {
      continue;
    }
    addCurveTopic(QString::fromStdString(topicName), ts);
  }
  _curveTree->collapseAll();
}

QTreeWidgetItem* ULogViewerWindow::addCurveTopic(const QString& topic, const LogSource::Timeseries& ts)
{
  auto* topicItem = new QTreeWidgetItem(_curveTree);
  topicItem->setText(0, topic);
  // The sample count is in the tooltip rather than a column of its own:
  // the pane is narrow and the names are what it is for.
  topicItem->setToolTip(0, QString("%1 samples").arg(ts.timestamps.size()));
  topicItem->setFlags(topicItem->flags() & ~Qt::ItemIsDragEnabled);

  for (const auto& [fieldName, values] : ts.data)
  {
    const QString field = QString::fromStdString(fieldName);
    auto* fieldItem = new QTreeWidgetItem(topicItem);
    // Field names carry a leading '/', so strip it for display but keep
    // the full "topic/field" as the curve's identity.
    fieldItem->setText(0, field.startsWith('/') ? field.mid(1) : field);
    fieldItem->setToolTip(0, QString("%1\n%2 samples").arg(topic + field).arg(values.size()));
    fieldItem->setData(0, kRoleCurveName, topic + field);
    fieldItem->setFlags(fieldItem->flags() | Qt::ItemIsDragEnabled);
  }
  return topicItem;
}

QString ULogViewerWindow::makeDerivedName(const QString& function, const QStringList& sources)
{
  QStringList parts;
  QString sharedTopic;
  for (const QString& name : sources)
  {
    const int slash = name.indexOf('/');
    const QString topic = slash > 0 ? name.left(slash) : QString();
    const QString field = slash > 0 ? name.mid(slash + 1) : QString();

    // "topic/a, b, c" rather than the topic three times over - a legend
    // entry has to stay readable. Only when the field is a plain name,
    // though: a nested one carries a '/' and would read back as a topic.
    if (!parts.isEmpty() && !topic.isEmpty() && topic == sharedTopic && !field.contains('/'))
    {
      parts.append(field);
      continue;
    }
    if (parts.isEmpty())
    {
      sharedTopic = topic;
    }
    parts.append(name);
  }
  return QString("%1(%2)").arg(function, parts.join(", "));
}

QStringList ULogViewerWindow::derivedSources(const QString& function, const QString& name)
{
  const QString prefix = function + '(';
  if (!name.startsWith(prefix) || !name.endsWith(')'))
  {
    return {};
  }
  const QString inner = name.mid(prefix.size(), name.size() - prefix.size() - 1);
  QStringList sources;
  QString topic;
  for (const QString& raw : inner.split(','))
  {
    const QString part = raw.trimmed();
    if (part.isEmpty())
    {
      return {};  // malformed - better to resolve to nothing than to guess
    }
    if (part.contains('/'))
    {
      sources.append(part);
      if (topic.isEmpty())
      {
        topic = part.left(part.indexOf('/'));
      }
    }
    else if (!topic.isEmpty())
    {
      sources.append(topic + '/' + part);  // shorthand: same topic as the first
    }
    else
    {
      return {};
    }
  }
  return sources;
}

bool ULogViewerWindow::isDerivedCurve(const QString& name)
{
  return !derivedSources("sum", name).isEmpty() || !derivedSources("norm", name).isEmpty() ||
         !derivedSources("atan2", name).isEmpty() || !derivedSources("atan2deg", name).isEmpty();
}

namespace
{
// Value of `series` nearest in time to `t`. The cursor only moves
// forward, so walking a whole timebase costs one pass rather than a
// binary search per sample.
double sampleNearest(const ULogCurveData& series, double t, size_t* cursor)
{
  size_t i = *cursor;
  while (i + 1 < series.x.size() && series.x[i + 1] <= t)
  {
    ++i;
  }
  *cursor = i;
  // i is the last sample at or before t; its successor may be closer.
  if (i + 1 < series.x.size() && (series.x[i + 1] - t) < (t - series.x[i]))
  {
    return series.y[i + 1];
  }
  return series.y[i];
}
}  // namespace

std::shared_ptr<const ULogCurveData> ULogViewerWindow::buildAtan2Curve(const QStringList& sources, bool degrees)
{
  if (sources.size() != 2)
  {
    return nullptr;
  }
  auto ys = curveData(sources[0]);
  auto xs = curveData(sources[1]);
  if (!ys || !xs || ys->x.empty() || xs->x.empty())
  {
    return nullptr;
  }

  // Y sets the timebase, as the first source does everywhere else here.
  auto out = std::make_shared<ULogCurveData>();
  out->x = ys->x;
  out->y.resize(ys->x.size());

  const double scale = degrees ? 180.0 / PI : 1.0;
  size_t cursor = 0;
  double yLo = std::numeric_limits<double>::max();
  double yHi = std::numeric_limits<double>::lowest();

  for (size_t i = 0; i < ys->x.size(); ++i)
  {
    const double x = sampleNearest(*xs, ys->x[i], &cursor);
    // atan2 is defined for every pair including (0, 0), so there is no
    // guard here - a heading from two near-zero components is noise, but
    // it is the log's noise and hiding it would be worse.
    const double angle = std::atan2(ys->y[i], x) * scale;
    out->y[i] = angle;
    if (std::isfinite(angle))
    {
      yLo = std::min(yLo, angle);
      yHi = std::max(yHi, angle);
    }
  }

  if (yLo > yHi)  // every sample non-finite
  {
    yLo = 0.0;
    yHi = 1.0;
  }
  out->xMin = out->x.front();
  out->xMax = out->x.back();
  out->yMin = yLo;
  out->yMax = yHi;
  return out;
}

std::shared_ptr<const ULogCurveData> ULogViewerWindow::buildCombinedCurve(const QStringList& sources,
                                                                          Combine combine)
{
  if (sources.isEmpty())
  {
    return nullptr;
  }

  std::vector<std::shared_ptr<const ULogCurveData>> parts;
  parts.reserve(sources.size());
  for (const QString& name : sources)
  {
    auto data = curveData(name);
    if (!data || data->x.empty())
    {
      return nullptr;  // one missing component and the result is meaningless
    }
    parts.push_back(std::move(data));
  }

  // The first source sets the timebase. Fields being combined are almost
  // always of one topic and so already share it; when they do not, the
  // others are sampled at the nearest time.
  const ULogCurveData& base = *parts.front();
  auto out = std::make_shared<ULogCurveData>();
  out->x = base.x;
  out->y.resize(base.x.size());

  std::vector<size_t> cursors(parts.size(), 0);
  double yMin = std::numeric_limits<double>::max();
  double yMax = std::numeric_limits<double>::lowest();

  for (size_t i = 0; i < base.x.size(); ++i)
  {
    const double t = base.x[i];
    double accumulated = 0.0;
    for (size_t p = 0; p < parts.size(); ++p)
    {
      const double v = (p == 0) ? base.y[i] : sampleNearest(*parts[p], t, &cursors[p]);
      accumulated += (combine == Combine::Norm) ? v * v : v;
    }
    // A NaN in any component carries through to the result rather than
    // being dropped: a sum that silently ignores a missing term reads as
    // a smaller total rather than as an unknown one.
    const double value = (combine == Combine::Norm) ? std::sqrt(accumulated) : accumulated;
    out->y[i] = value;
    if (std::isfinite(value))
    {
      yMin = std::min(yMin, value);
      yMax = std::max(yMax, value);
    }
  }

  if (yMin > yMax)  // every sample non-finite
  {
    yMin = 0.0;
    yMax = 1.0;
  }
  out->xMin = out->x.front();
  out->xMax = out->x.back();
  out->yMin = yMin;
  out->yMax = yMax;
  return out;
}

std::shared_ptr<const ULogCurveData> ULogViewerWindow::curveData(const QString& curveName)
{
  const auto cached = _curveCache.constFind(curveName);
  if (cached != _curveCache.constEnd())
  {
    return *cached;
  }
  if (!_parser)
  {
    return nullptr;
  }

  // A derived curve is computed from other curves rather than read out of
  // the log, and its name contains '/' characters that are none of the
  // topic/field split below's business.
  if (isDerivedCurve(curveName))
  {
    std::shared_ptr<const ULogCurveData> derived;
    if (const QStringList sources = derivedSources("sum", curveName); !sources.isEmpty())
    {
      derived = buildCombinedCurve(sources, Combine::Sum);
    }
    else if (const QStringList norms = derivedSources("norm", curveName); !norms.isEmpty())
    {
      derived = buildCombinedCurve(norms, Combine::Norm);
    }
    else if (const QStringList degrees = derivedSources("atan2deg", curveName); !degrees.isEmpty())
    {
      derived = buildAtan2Curve(degrees, /*degrees=*/true);
    }
    else
    {
      derived = buildAtan2Curve(derivedSources("atan2", curveName), /*degrees=*/false);
    }

    if (derived)
    {
      _curveCache.insert(curveName, derived);
    }
    return derived;
  }

  // Both topic and field can contain slashes, e.g. /vio/pose/pose/position/x.
  const auto& series = _vioRuns.count(curveName.section('/', 0, 0).toStdString())
                           ? _vioRuns : _parser->timeseries();
  const LogSource::Timeseries* sourceSeries = nullptr;
  const std::vector<double>* values = nullptr;
  for (int slash = curveName.lastIndexOf('/'); slash > 0 && !values; slash = curveName.lastIndexOf('/', slash - 1))
  {
    const auto topic = series.find(curveName.left(slash).toStdString());
    if (topic == series.end())
      continue;
    const auto field = curveName.mid(slash).toStdString();
    for (const auto& column : topic->second.data)
    {
      if (column.first == field)
      {
        sourceSeries = &topic->second;
        values = &column.second;
        break;
      }
    }
  }
  if (!values || values->empty() || sourceSeries->timestamps.empty())
    return nullptr;
  const auto& ts = *sourceSeries;

  auto data = std::make_shared<ULogCurveData>();
  const size_t count = std::min(values->size(), ts.timestamps.size());
  // Some log topics deliver samples out of date order. The time plot's
  // range lookup and decimation both rely on ascending timestamps.
  std::vector<size_t> order;
  if (!std::is_sorted(ts.timestamps.begin(), ts.timestamps.begin() + count))
  {
    order.resize(count);
    std::iota(order.begin(), order.end(), size_t{0});
    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
      return ts.timestamps[a] < ts.timestamps[b];
    });
  }
  data->x.reserve(count);
  data->y.reserve(count);

  double yMin = std::numeric_limits<double>::max();
  double yMax = std::numeric_limits<double>::lowest();

  for (size_t i = 0; i < count; ++i)
  {
    const size_t source = order.empty() ? i : order[i];
    const double t = (static_cast<double>(ts.timestamps[source]) - _logStartUsec) / 1e6;
    const double v = (*values)[source];
    data->x.push_back(t);
    data->y.push_back(v);
    if (std::isfinite(v))
    {
      yMin = std::min(yMin, v);
      yMax = std::max(yMax, v);
    }
  }

  if (yMin > yMax)  // every sample non-finite
  {
    yMin = 0.0;
    yMax = 1.0;
  }
  data->xMin = data->x.front();
  data->xMax = data->x.back();
  data->yMin = yMin;
  data->yMax = yMax;

  _curveCache.insert(curveName, data);
  return data;
}

void ULogViewerWindow::addCurvesToPlot(ULogPlotWidget* plot, const QStringList& curveNames)
{
  if (!plot)
  {
    return;
  }
  // An XY plot's X axis is a signal's value, not time, so a time curve has
  // nothing to be drawn against there.
  if (plot->isXYPlot() && !curveNames.isEmpty())
  {
    QMessageBox::information(this, "Plot",
                             "This plot draws XY curves, whose X axis is a signal rather "
                             "than time.\n\n"
                             "Drop the timeseries on another plot, or remove the XY curves "
                             "from this one first (right-click a legend entry).");
    return;
  }
  for (const QString& name : curveNames)
  {
    if (auto data = curveData(name))
    {
      plot->addCurve(name, data);
    }
  }
}

std::shared_ptr<const ULogCurveData> ULogViewerWindow::buildXYCurve(const QString& xName, const QString& yName)
{
  auto xs = curveData(xName);
  auto ys = curveData(yName);
  if (!xs || !ys || xs->x.empty() || ys->x.empty())
  {
    return nullptr;
  }

  auto out = std::make_shared<ULogCurveData>();
  out->xyTime = ys->x;
  out->x.reserve(ys->y.size());
  out->y.reserve(ys->y.size());

  double xLo = std::numeric_limits<double>::max();
  double xHi = std::numeric_limits<double>::lowest();
  double yLo = std::numeric_limits<double>::max();
  double yHi = std::numeric_limits<double>::lowest();

  // Fields of the same message belong together sample for sample, even
  // when consecutive messages share a timestamp. For different timebases
  // match each Y sample to the nearest X sample.
  const bool sharedTimebase = xs->x == ys->x;
  for (size_t i = 0; i < ys->x.size(); ++i)
  {
    size_t idx = i;
    if (!sharedTimebase)
    {
      const double t = ys->x[i];
      const auto it = std::lower_bound(xs->x.begin(), xs->x.end(), t);
      idx = static_cast<size_t>(it - xs->x.begin());
      if (idx >= xs->x.size())
      {
        idx = xs->x.size() - 1;
      }
      else if (idx > 0 && (xs->x[idx] - t) > (t - xs->x[idx - 1]))
      {
        --idx;
      }
    }

    const double xv = xs->y[idx];
    const double yv = ys->y[i];
    out->x.push_back(xv);
    out->y.push_back(yv);
    if (std::isfinite(xv) && std::isfinite(yv))
    {
      xLo = std::min(xLo, xv);
      xHi = std::max(xHi, xv);
      yLo = std::min(yLo, yv);
      yHi = std::max(yHi, yv);
    }
  }

  if (xLo > xHi)
  {
    return nullptr;
  }
  // Preserve the trajectory's sample order. The plot projects XY points
  // directly and uses these bounds for fitting.
  out->xMin = xLo;
  out->xMax = xHi;
  out->yMin = yLo;
  out->yMax = yHi;
  return out;
}

void ULogViewerWindow::addXYCurveToPlot(ULogPlotWidget* plot, const QStringList& curveNames)
{
  if (!plot || curveNames.size() != 2)
  {
    return;
  }
  auto xy = buildXYCurve(curveNames[0], curveNames[1]);
  if (!xy)
  {
    return;
  }
  plot->addXYCurve(curveNames[1] + "  vs  " + curveNames[0], curveNames, xy);
}

QJsonArray ULogViewerWindow::captureLayout(bool carryOver) const
{
  QJsonArray tabs;
  for (int i = 0; i < _plotTabs->tabCount(); ++i)
  {
    ULogPlotGrid* grid = _plotTabs->gridAt(i);
    if (!grid)
    {
      continue;
    }
    if (carryOver && grid->property("vioComparison").toBool())
      continue;
    QJsonObject tab = grid->saveLayout();
    tab["name"] = _plotTabs->tabName(i);
    tabs.append(tab);
  }
  return tabs;
}

void ULogViewerWindow::applyLayout(const QJsonArray& tabs, bool refit)
{
  if (tabs.isEmpty())
  {
    return;
  }

  // Curve names are resolved against whatever file is currently loaded, so
  // a layout survives both a saved-layout file and a change of log. Names
  // this log does not have are kept by the plot (see
  // ULogPlotWidget::setUnresolvedCurves) and reported, rather than
  // vanishing without a word.
  QStringList missing;
  auto resolver = [this, &missing](const QString& name) {
    auto data = curveData(name);
    if (!data)
    {
      if (!missing.contains(name))
      {
        missing.append(name);
      }
      return data;
    }
    // A layout can name derived curves too; put them back in the tree so
    // they stay draggable after a reload or a change of log.
    if (isDerivedCurve(name))
    {
      addComputedCurveItem(name);
    }
    return data;
  };

  _plotTabs->resetToSingleTab();
  for (int i = 0; i < tabs.size(); ++i)
  {
    const QJsonObject tabObj = tabs[i].toObject();
    ULogPlotGrid* grid = (i == 0) ? _plotTabs->gridAt(0) : _plotTabs->addTab(tabObj["name"].toString());
    if (i == 0)
    {
      // gridAt(0) already exists after the reset; rename it to match.
      _plotTabs->setTabName(0, tabObj["name"].toString());
    }
    if (!grid)
    {
      continue;
    }
    grid->restoreLayout(tabObj, resolver);
    if (refit)
    {
      // A different log covers a different time span, so the ranges saved
      // with the layout would leave the curves off screen.
      grid->zoomAllToFit();
    }
  }

  showMissingCurveNotice(missing);
}

// A plot that empties itself when a log is opened is alarming, and the
// reason - this log simply does not carry that signal, which is the norm
// between PX4 and ArduPilot files - is invisible. So say so, and say that
// the curves are being held rather than thrown away.
void ULogViewerWindow::showMissingCurveNotice(const QStringList& missing)
{
  if (missing.isEmpty())
  {
    _curveNoticeLabel->clear();
    _curveNoticeLabel->hide();
    return;
  }

  _curveNoticeLabel->setText(QString("%1 curve%2 not in this log - kept for when you open one that has %3")
                                 .arg(missing.size())
                                 .arg(missing.size() == 1 ? "" : "s")
                                 .arg(missing.size() == 1 ? "it" : "them"));
  QStringList shown = missing.mid(0, 30);
  if (missing.size() > shown.size())
  {
    shown.append(QString("... and %1 more").arg(missing.size() - shown.size()));
  }
  _curveNoticeLabel->setToolTip(shown.join('\n'));
  _curveNoticeLabel->show();
}

void ULogViewerWindow::onSaveLayoutClicked()
{
  const QString path =
      QFileDialog::getSaveFileName(this, "Save plot layout", QString(), "Plot layout (*.json)");
  if (path.isEmpty())
  {
    return;
  }

  const QJsonArray tabs = captureLayout();

  QJsonObject root;
  root["version"] = 1;
  root["tabs"] = tabs;

  QFile file(path);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
  {
    QMessageBox::warning(this, "Save Failed", "Could not write:\n" + path);
    return;
  }
  file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
}

void ULogViewerWindow::onLoadLayoutClicked()
{
  const QString path =
      QFileDialog::getOpenFileName(this, "Load plot layout", QString(), "Plot layout (*.json)");
  if (path.isEmpty())
  {
    return;
  }

  QFile file(path);
  if (!file.open(QIODevice::ReadOnly))
  {
    QMessageBox::warning(this, "Load Failed", "Could not read:\n" + path);
    return;
  }

  QJsonParseError error{};
  const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &error);
  if (error.error != QJsonParseError::NoError || !doc.isObject())
  {
    QMessageBox::warning(this, "Load Failed", "Not a valid layout file:\n" + error.errorString());
    return;
  }

  applyLayout(doc.object()["tabs"].toArray(), /*refit=*/false);
}

void ULogViewerWindow::onCurveActivated(QTreeWidgetItem* item, int)
{
  if (!item)
  {
    return;
  }
  const QString name = item->data(0, kRoleCurveName).toString();
  if (name.isEmpty())
  {
    return;  // a topic row - double-click just expands it
  }
  addCurvesToPlot(_plotTabs->activePlot(), { name });
}

void ULogViewerWindow::addComputedCurveItem(const QString& curveName)
{
  if (!_computedTopicItem)
  {
    _computedTopicItem = new QTreeWidgetItem(_curveTree);
    _computedTopicItem->setText(0, "computed");
    _computedTopicItem->setToolTip(0, "Curves derived from the log rather than read out of it.");
    _computedTopicItem->setFlags(_computedTopicItem->flags() & ~Qt::ItemIsDragEnabled);
    // Keep it at the top: it is short, and it is the part of the tree the
    // user just made.
    _curveTree->takeTopLevelItem(_curveTree->indexOfTopLevelItem(_computedTopicItem));
    _curveTree->insertTopLevelItem(0, _computedTopicItem);
  }

  for (int i = 0; i < _computedTopicItem->childCount(); ++i)
  {
    if (_computedTopicItem->child(i)->data(0, kRoleCurveName).toString() == curveName)
    {
      return;  // already there
    }
  }

  auto* item = new QTreeWidgetItem(_computedTopicItem);
  item->setText(0, curveName);
  item->setToolTip(0, curveName);
  item->setData(0, kRoleCurveName, curveName);
  item->setFlags(item->flags() | Qt::ItemIsDragEnabled);
  _computedTopicItem->setExpanded(true);

  // Remembered for the next log, whatever becomes of the plot it was
  // added to.
  if (!_computedCurves.contains(curveName))
  {
    _computedCurves.append(curveName);
  }
}

void ULogViewerWindow::restoreComputedCurves()
{
  // Iterated over a copy: addComputedCurveItem() appends to the list.
  const QStringList remembered = _computedCurves;
  for (const QString& name : remembered)
  {
    // Recomputed from the log now open. One that does not carry the
    // components is simply left out of its tree until a log that does
    // comes along - the definition itself is never thrown away.
    if (curveData(name))
    {
      addComputedCurveItem(name);
    }
  }
}

void ULogViewerWindow::addFoldedCurveFromSelection(const QString& function, const QString& what,
                                                  const QString& help)
{
  QStringList names;
  for (QTreeWidgetItem* item : _curveTree->selectedItems())
  {
    const QString name = item->data(0, kRoleCurveName).toString();
    if (!name.isEmpty())
    {
      names.append(name);  // topic rows carry no curve name, so are skipped
    }
  }

  if (names.size() < 2)
  {
    QMessageBox::information(this, what,
                             QString("Select two or more timeseries in the list on the left "
                                     "(ctrl-click or shift-click), then press this button.\n\n%1")
                                 .arg(help));
    return;
  }

  for (const QString& name : names)
  {
    // Nesting one of these would produce a name with commas inside its
    // own sources, which nothing could read back.
    if (isDerivedCurve(name))
    {
      QMessageBox::information(this, what,
                               QString("A %1 cannot be taken of another computed curve.\n\n"
                                       "Select the logged timeseries themselves instead.")
                                   .arg(what.toLower()));
      return;
    }
  }

  ULogPlotWidget* plot = _plotTabs->activePlot();
  if (!plot)
  {
    return;
  }

  const QString curveName = makeDerivedName(function, names);
  if (!curveData(curveName))
  {
    QMessageBox::warning(this, what, "Those timeseries could not be combined - one of them has no samples.");
    return;
  }

  addComputedCurveItem(curveName);
  addCurvesToPlot(plot, { curveName });
}

void ULogViewerWindow::onPlotNormClicked()
{
  addFoldedCurveFromSelection("norm", "Norm",
                              "Their Euclidean norm sqrt(a² + b² + ...) is added to the "
                              "highlighted plot as a single curve.");
}

void ULogViewerWindow::onPlotSumClicked()
{
  addFoldedCurveFromSelection("sum", "Sum",
                              "Their sum a + b + ... is added to the highlighted plot as a "
                              "single curve - the four motors' outputs become the total, "
                              "two currents become the current drawn between them.");
}

void ULogViewerWindow::onPlotAtan2Clicked()
{
  QStringList names;
  for (QTreeWidgetItem* item : _curveTree->selectedItems())
  {
    const QString name = item->data(0, kRoleCurveName).toString();
    if (!name.isEmpty())
    {
      names.append(name);
    }
  }

  if (names.size() != 2)
  {
    QMessageBox::information(this, "atan2",
                             "Select exactly two timeseries in the list on the left "
                             "(ctrl-click or shift-click), then press this button.\n\n"
                             "They become the y and x of atan2(y, x), added to the "
                             "highlighted plot as a single curve.");
    return;
  }
  for (const QString& name : names)
  {
    if (isDerivedCurve(name))
    {
      QMessageBox::information(this, "atan2",
                               "atan2 cannot be taken of another computed curve.\n\n"
                               "Select the logged timeseries themselves instead.");
      return;
    }
  }

  ULogPlotWidget* plot = _plotTabs->activePlot();
  if (!plot)
  {
    return;
  }

  // Which signal is y and which is x has to be asked rather than assumed:
  // the tree hands its selection over in list order, and getting the pair
  // the wrong way round gives a plausible-looking angle that is wrong by
  // 90 degrees.
  QDialog dialog(this);
  dialog.setWindowTitle("atan2(y, x)");
  auto* form = new QFormLayout(&dialog);

  auto* yCombo = new QComboBox(&dialog);
  auto* xCombo = new QComboBox(&dialog);
  yCombo->addItems(names);
  xCombo->addItems(names);
  yCombo->setCurrentIndex(0);
  xCombo->setCurrentIndex(1);

  auto* unitCombo = new QComboBox(&dialog);
  unitCombo->addItem(QString("degrees (-180 to 180%1)").arg(QChar(ushort(0x00B0))), true);
  unitCombo->addItem(QString("radians (-%1 to %1)").arg(QChar(ushort(0x03C0))), false);

  form->addRow("y (numerator)", yCombo);
  form->addRow("x (denominator)", xCombo);
  form->addRow("Output", unitCombo);

  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  form->addRow(buttons);

  if (dialog.exec() != QDialog::Accepted)
  {
    return;
  }
  if (yCombo->currentIndex() == xCombo->currentIndex())
  {
    QMessageBox::information(this, "atan2", "y and x have to be different signals.");
    return;
  }

  const bool degrees = unitCombo->currentData().toBool();
  const QString curveName =
      makeDerivedName(degrees ? "atan2deg" : "atan2", { yCombo->currentText(), xCombo->currentText() });
  if (!curveData(curveName))
  {
    QMessageBox::warning(this, "atan2", "Those timeseries could not be combined - one of them has no samples.");
    return;
  }

  addComputedCurveItem(curveName);
  addCurvesToPlot(plot, { curveName });
}

QVector<ULog3DPoint> ULogViewerWindow::buildXYZSeries(const QStringList& names)
{
  QVector<ULog3DPoint> series;
  if (names.size() != 3)
  {
    return series;
  }

  std::shared_ptr<const ULogCurveData> axes[3];
  for (int i = 0; i < 3; ++i)
  {
    axes[i] = curveData(names[i]);
    if (!axes[i] || axes[i]->x.empty())
    {
      return series;
    }
  }

  // The first axis provides the timebase; the other two are sampled at
  // the nearest time, which costs nothing when all three are fields of
  // one topic (the usual case) and is still right when they are not.
  const ULogCurveData& base = *axes[0];
  series.reserve(static_cast<int>(base.x.size()));
  size_t cursorY = 0;
  size_t cursorZ = 0;
  for (size_t i = 0; i < base.x.size(); ++i)
  {
    ULog3DPoint p;
    p.t = base.x[i];
    p.x = base.y[i];
    p.y = sampleNearest(*axes[1], p.t, &cursorY);
    p.z = sampleNearest(*axes[2], p.t, &cursorZ);
    series.append(p);
  }
  return series;
}

void ULogViewerWindow::onPlot3DClicked()
{
  QStringList names;
  for (QTreeWidgetItem* item : _curveTree->selectedItems())
  {
    const QString name = item->data(0, kRoleCurveName).toString();
    if (!name.isEmpty())
    {
      names.append(name);
    }
  }

  if (names.size() != 3)
  {
    QMessageBox::information(this, "3D plot",
                             "Select exactly three timeseries in the list on the left "
                             "(ctrl-click or shift-click), then press this button.\n\n"
                             "They become the X, Y and Z axes of a 3D plot, in the order "
                             "they appear in the list.");
    return;
  }

  const QVector<ULog3DPoint> series = buildXYZSeries(names);
  if (series.isEmpty())
  {
    QMessageBox::warning(this, "3D plot", "Those timeseries could not be combined - one of them has no samples.");
    return;
  }

  // A window of its own rather than a pane: a 3D view wants room, and
  // several of them side by side is how one sensor gets compared with
  // another. Closing one disposes of it.
  auto* window = new QWidget(this, Qt::Window);
  window->setAttribute(Qt::WA_DeleteOnClose);
  window->setWindowTitle(QString("3D Plot - %1 - %2").arg(names.join(", "), _fileLabel->text()));
  ScreenScaling::applyPreferredSize(window, 760, 640);

  auto* layout = new QVBoxLayout(window);
  auto* toolbar = new QHBoxLayout;
  auto* view = new ULog3DPlotWidget(window);

  auto* styleCombo = new QComboBox(window);
  styleCombo->addItem("Points + line", ULog3DPlotWidget::PointsAndLine);
  styleCombo->addItem("Points", ULog3DPlotWidget::Points);
  styleCombo->addItem("Line", ULog3DPlotWidget::Line);
  connect(styleCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), view, [view, styleCombo](int index) {
    view->setStyle(static_cast<ULog3DPlotWidget::Style>(styleCombo->itemData(index).toInt()));
  });

  // Sight views. "Custom" is not something to pick - it is what the combo
  // falls back to once the view has been orbited by hand.
  auto* viewCombo = new QComboBox(window);
  for (int v = ULog3DPlotWidget::FrontView; v <= ULog3DPlotWidget::ObliqueView; ++v)
  {
    const auto standard = static_cast<ULog3DPlotWidget::StandardView>(v);
    viewCombo->addItem(ULog3DPlotWidget::standardViewName(standard), v);
  }
  viewCombo->addItem("Custom", -1);
  viewCombo->setToolTip("Front, Rear, Left, Right, Top and Bottom look straight down one\n"
                        "axis and are drawn without perspective, so they read as flat 2D\n"
                        "projections and a length measured off them is true.\n\n"
                        "Isometric shows all three axes at once, equally foreshortened.\n"
                        "Perspective is a real camera - nearer is bigger. Oblique keeps\n"
                        "the front face square on and shears the depth axis behind it.\n\n"
                        "Keys 1-6 pick the sight views in the plot itself, 7/8/9 the\n"
                        "isometric, perspective and oblique ones, 0 the default.");
  connect(viewCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), view, [view, viewCombo](int index) {
    const int standard = viewCombo->itemData(index).toInt();
    if (standard >= 0)
    {
      view->setStandardView(static_cast<ULog3DPlotWidget::StandardView>(standard));
    }
  });
  // Keep the picker honest when the view is orbited with the mouse, or
  // changed by a key press or Reset View.
  connect(view, &ULog3DPlotWidget::orientationChanged, viewCombo, [view, viewCombo]() {
    const int standard = view->currentStandardView();
    const int index = viewCombo->findData(standard >= 0 ? standard : -1);
    if (index >= 0 && index != viewCombo->currentIndex())
    {
      const QSignalBlocker blocker(viewCombo);
      viewCombo->setCurrentIndex(index);
    }
  });

  auto* equalAxes = new QCheckBox("Equal axes", window);
  equalAxes->setChecked(true);
  equalAxes->setToolTip("One scale for all three axes, so a sphere stays round.\n"
                        "Turn it off to stretch each axis to its own range.");
  connect(equalAxes, &QCheckBox::toggled, view, &ULog3DPlotWidget::setEqualAxes);

  auto* colorByTime = new QCheckBox("Colour by time", window);
  colorByTime->setChecked(true);
  colorByTime->setToolTip("Blue at the start of the log, red at the end.");
  connect(colorByTime, &QCheckBox::toggled, view, &ULog3DPlotWidget::setColorByTime);

  auto* resetButton = new QPushButton("Reset View", window);
  connect(resetButton, &QPushButton::clicked, view, &ULog3DPlotWidget::resetView);

  toolbar->addWidget(new QLabel("View:", window));
  toolbar->addWidget(viewCombo);
  toolbar->addWidget(new QLabel("Draw:", window));
  toolbar->addWidget(styleCombo);
  toolbar->addWidget(equalAxes);
  toolbar->addWidget(colorByTime);
  toolbar->addWidget(resetButton);
  toolbar->addStretch();
  layout->addLayout(toolbar);
  layout->addWidget(view, /*stretch=*/1);

  view->setSeries(series, names[0], names[1], names[2]);
  window->show();

  // Tracked so the next log redraws it. QPointer, because the window
  // deletes itself when closed.
  _plot3DViews.append(Plot3DView{ view, window, names });
}

void ULogViewerWindow::refresh3DViews()
{
  for (int i = static_cast<int>(_plot3DViews.size()) - 1; i >= 0; --i)
  {
    Plot3DView& open = _plot3DViews[i];
    if (open.view.isNull())
    {
      _plot3DViews.remove(i);  // the window has been closed
      continue;
    }

    const QVector<ULog3DPoint> series = buildXYZSeries(open.names);
    if (series.isEmpty())
    {
      // The signals are not in this log. Emptying the view is the honest
      // answer - leaving the previous flight on screen under the same
      // title is how a reading gets attributed to the wrong log.
      open.view->clear();
      open.view->setPlaceholder(QString("Not in this log:\n\n%1").arg(open.names.join('\n')));
    }
    else
    {
      open.view->setSeries(series, open.names[0], open.names[1], open.names[2]);
    }
    if (!open.window.isNull())
    {
      open.window->setWindowTitle(QString("3D Plot - %1 - %2").arg(open.names.join(", "), _fileLabel->text()));
    }
  }
}

void ULogViewerWindow::onCurveSearchChanged(const QString& text)
{
  const QString needle = text.trimmed().toLower();

  for (int i = 0; i < _curveTree->topLevelItemCount(); ++i)
  {
    QTreeWidgetItem* topicItem = _curveTree->topLevelItem(i);
    const bool topicMatches = needle.isEmpty() || topicItem->text(0).toLower().contains(needle);

    int visibleChildren = 0;
    for (int j = 0; j < topicItem->childCount(); ++j)
    {
      QTreeWidgetItem* fieldItem = topicItem->child(j);
      // Match against the full "topic/field" name, so a query like
      // "battery volt" style narrowing on either part works.
      const QString full = fieldItem->data(0, kRoleCurveName).toString().toLower();
      const bool matches = topicMatches || full.contains(needle);
      fieldItem->setHidden(!matches);
      if (matches)
      {
        ++visibleChildren;
      }
    }

    topicItem->setHidden(visibleChildren == 0);
    // Auto-expand while filtering so matches are visible without another
    // click; collapse again when the filter is cleared.
    topicItem->setExpanded(!needle.isEmpty() && visibleChildren > 0);
  }
}

void ULogViewerWindow::populateInfo()
{
  if (!_parser)
  {
    return;
  }

  const auto& info = _parser->info();
  // The multi-part records (ULog INFO_MULTIPLE) get a row each too - the
  // boot console output, the pre/post-flight perf dumps. Their values run
  // to thousands of characters, so the row shows the first line and the
  // whole thing is in the tooltip.
  const auto& multi = _parser->infoMultiple();
  int multiRows = 0;
  for (const auto& [key, values] : multi)
  {
    (void)key;
    multiRows += static_cast<int>(values.size());
  }
  // One synthetic row when the file on disk was encrypted: what the log
  // says about itself has no idea it was, and it is worth knowing which
  // logs a build is protecting.
  _infoTable->setRowCount(static_cast<int>(info.size()) + multiRows + (_fileWasEncrypted ? 1 : 0));

  int row = 0;
  if (_fileWasEncrypted)
  {
    auto* keyItem = new QTableWidgetItem("log_encryption");
    keyItem->setFlags(keyItem->flags() & ~Qt::ItemIsEditable);
    _infoTable->setItem(row, 0, keyItem);
    auto* valueItem = new QTableWidgetItem("(decrypted on open)");
    valueItem->setFlags(valueItem->flags() & ~Qt::ItemIsEditable);
    _infoTable->setItem(row, 1, valueItem);
    ++row;
  }
  for (const auto& [key, value] : info)
  {
    auto* keyItem = new QTableWidgetItem(QString::fromStdString(key));
    keyItem->setFlags(keyItem->flags() & ~Qt::ItemIsEditable);
    _infoTable->setItem(row, 0, keyItem);

    auto* valueItem = new QTableWidgetItem(QString::fromStdString(value));
    valueItem->setFlags(valueItem->flags() & ~Qt::ItemIsEditable);
    _infoTable->setItem(row, 1, valueItem);
    ++row;
  }

  for (const auto& [key, values] : multi)
  {
    for (size_t i = 0; i < values.size(); ++i)
    {
      const QString name = values.size() == 1
                               ? QString::fromStdString(key)
                               : QString("%1 (%2)").arg(QString::fromStdString(key)).arg(i + 1);
      auto* keyItem = new QTableWidgetItem(name);
      keyItem->setFlags(keyItem->flags() & ~Qt::ItemIsEditable);
      _infoTable->setItem(row, 0, keyItem);

      const QString text = QString::fromStdString(values[i]);
      const QStringList lines = text.split('\n');
      auto* valueItem = new QTableWidgetItem(QString("%1  [%2 line%3, %4 bytes]")
                                                 .arg(lines.value(0).left(120))
                                                 .arg(lines.size())
                                                 .arg(lines.size() == 1 ? "" : "s")
                                                 .arg(text.size()));
      valueItem->setFlags(valueItem->flags() & ~Qt::ItemIsEditable);
      // A tooltip is the only place a 4 kB console dump fits; the report
      // (section 03) prints it in full.
      valueItem->setToolTip(text);
      _infoTable->setItem(row, 1, valueItem);
      ++row;
    }
  }
}

// Reveals the two hidden tabs:
//  - Properties, once the file-name label of a loaded log has been
//    clicked kPropertiesUnlockClicks times (counted only while a file is
//    loaded, and restarted with every new file);
//  - Analysis, once the "Replay" tab label has been clicked
//    kAnalysisUnlockClicks times in a row and the passphrase has been
//    entered.
bool ULogViewerWindow::eventFilter(QObject* watched, QEvent* event)
{
  // Counted on the press, not the release: the window's contents sit in a
  // QGraphicsProxyWidget (ScreenScaling::fitContentToWindow), and a QLabel
  // ignores presses, so the scene never grabs the mouse for it and the
  // release never reaches the label. A quick second click arrives as a
  // double-click instead of a press.
  if (watched == _fileLabel &&
      (event->type() == QEvent::MouseButtonPress || event->type() == QEvent::MouseButtonDblClick))
  {
    const auto* mouseEvent = static_cast<QMouseEvent*>(event);
    QWidget* properties = _sourceFormat == "MCAP" ? static_cast<QWidget*>(_continuity) : _paramTab;
    if (mouseEvent->button() == Qt::LeftButton && _parser && _tabs->indexOf(properties) < 0 &&
        ++_fileLabelClicks >= kPropertiesUnlockClicks)
    {
      if (properties == _continuity)
      {
        const auto* recording = static_cast<const McapParser*>(_parser.get());
        _continuity->setReport(&recording->continuityReport(), _loadedPath);
      }
      const int index = _tabs->indexOf(_infoTable->parentWidget()) + 1;
      _tabs->insertTab(index, properties, "Properties");
      _tabs->setCurrentWidget(properties);
    }
  }

  if (!_analysisUnlocked && watched == _tabs->tabBar() && event->type() == QEvent::MouseButtonRelease)
  {
    const auto* mouseEvent = static_cast<QMouseEvent*>(event);
    const int replayIndex = _tabs->indexOf(_replayPanel);
    if (mouseEvent->button() == Qt::LeftButton && replayIndex >= 0 &&
        _tabs->tabBar()->tabAt(mouseEvent->pos()) == replayIndex)
    {
      // "In a row" is what makes this a deliberate gesture rather than
      // something normal use stumbles into: a pause restarts the count.
      const qint64 now = QDateTime::currentMSecsSinceEpoch();
      _replayTabClicks = (now - _lastReplayTabClickMs > kAnalysisClickGapMs) ? 1 : _replayTabClicks + 1;
      _lastReplayTabClickMs = now;

      if (_replayTabClicks >= kAnalysisUnlockClicks)
      {
        _replayTabClicks = 0;
        bool accepted = false;
        const QString entered =
            QInputDialog::getText(this, "Analysis", "Password:", QLineEdit::Password, QString(), &accepted);
        if (accepted)
        {
          const QByteArray digest =
              QCryptographicHash::hash(entered.toUtf8(), QCryptographicHash::Sha256).toHex();
          if (digest == kAnalysisUnlockHash)
          {
            _analysisUnlocked = true;
            const int index = _tabs->indexOf(_replayPanel) + 1;
            _tabs->insertTab(index, _analysisTab, "Analysis");
            _tabs->setCurrentWidget(_analysisTab);
            populateAnalysis();
          }
          else
          {
            QMessageBox::warning(this, "Analysis", "Incorrect password.");
          }
        }
      }
    }
  }

  if (watched == _infoTable->viewport() &&
      (event->type() == QEvent::MouseButtonPress || event->type() == QEvent::MouseButtonDblClick))
  {
    const auto* mouseEvent = static_cast<QMouseEvent*>(event);
    if (mouseEvent->button() == Qt::LeftButton && _parser)
    {
      QTableWidgetItem* clickedItem = _infoTable->itemAt(mouseEvent->pos());
      QTableWidgetItem* keyItem = clickedItem ? _infoTable->item(clickedItem->row(), 0) : nullptr;
      if (keyItem && keyItem->text() == "sys_uuid")
      {
        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        _sysUuidClicks = (now - _lastSysUuidClickMs > kDecryptExportClickGapMs) ? 1 : _sysUuidClicks + 1;
        _lastSysUuidClickMs = now;

        if (_sysUuidClicks >= kDecryptExportUnlockClicks)
        {
          _sysUuidClicks = 0;
          // Deferred so the modal password dialog does not open while the
          // table viewport is still handling the mouse press.
          QTimer::singleShot(0, this, &ULogViewerWindow::exportDecryptedUlog);
        }
      }
      else
      {
        _sysUuidClicks = 0;
      }
    }
  }

  return QWidget::eventFilter(watched, event);
}

void ULogViewerWindow::exportDecryptedUlog()
{
  if (!_parser || _fileBytes.empty())
  {
    return;
  }

  bool accepted = false;
  const QString entered =
      QInputDialog::getText(this, "Export Decrypted ULog", "Password:", QLineEdit::Password, QString(), &accepted);
  if (!accepted)
  {
    return;
  }

  const QByteArray digest = QCryptographicHash::hash(entered.toUtf8(), QCryptographicHash::Sha256).toHex();
  if (digest != kDecryptExportHash)
  {
    QMessageBox::warning(this, "Export Decrypted ULog", "Incorrect password.");
    return;
  }

  if (!_fileWasEncrypted || _sourceFormat != "ULog")
  {
    QMessageBox::information(this, "Export Decrypted ULog",
                             "The currently loaded file is not an encrypted PX4 ULog.");
    return;
  }

  const QFileInfo srcInfo(_loadedPath);
  const QString suggested = srcInfo.dir().filePath(srcInfo.completeBaseName() + "_decrypted.ulg");
  QString savePath = QFileDialog::getSaveFileName(this, "Save Standard ULog", suggested,
                                                  "PX4 ULog (*.ulg *.ulog);;All Files (*)");
  if (savePath.isEmpty())
  {
    return;
  }
  if (QFileInfo(savePath).suffix().isEmpty())
  {
    savePath += ".ulg";
  }

  QFile out(savePath);
  if (!out.open(QIODevice::WriteOnly | QIODevice::Truncate))
  {
    QMessageBox::warning(this, "Export Failed",
                         QString("Could not open \"%1\" for writing:\n%2").arg(savePath, out.errorString()));
    return;
  }

  const qint64 totalBytes = static_cast<qint64>(_fileBytes.size());
  const qint64 written = out.write(_fileBytes.data(), totalBytes);
  if (written != totalBytes || !out.flush())
  {
    const QString err = out.errorString();
    out.close();
    QMessageBox::warning(this, "Export Failed", QString("Could not write \"%1\":\n%2").arg(savePath, err));
    return;
  }
  out.close();

  QMessageBox::information(this, "Export Decrypted ULog",
                           QString("Saved standard ULog (%1 bytes) to:\n%2").arg(totalBytes).arg(savePath));
}

void ULogViewerWindow::populateParameters()
{
  if (!_parser)
  {
    return;
  }

  // The log stores parameters in the order they were written; sort by name
  // so the table (and the export) reads like a parameter file.
  std::vector<LogSource::Parameter> params = _parser->parameters();
  std::sort(params.begin(), params.end(),
            [](const LogSource::Parameter& a, const LogSource::Parameter& b) { return a.name < b.name; });

  // Sorting must be off while filling, otherwise rows move under us.
  _paramTable->setSortingEnabled(false);
  _paramTable->setRowCount(static_cast<int>(params.size()));

  for (int row = 0; row < static_cast<int>(params.size()); ++row)
  {
    const LogSource::Parameter& param = params[static_cast<size_t>(row)];

    _paramTable->setItem(row, 0, new QTableWidgetItem(QString::fromStdString(param.name)));
    _paramTable->setItem(row, 1, new QTableWidgetItem(QString::fromStdString(param.type)));

    _paramTable->setItem(row, 2, new QTableWidgetItem(formatParamValue(param)));
  }
  _paramTable->setSortingEnabled(true);

  _paramCountLabel->setText(QString("%1 parameters").arg(params.size()));
  applyParamFilter(_paramSearch->text());
}

void ULogViewerWindow::onParamSearchChanged(const QString& text)
{
  applyParamFilter(text);
}

void ULogViewerWindow::applyParamFilter(const QString& text)
{
  const QString needle = text.trimmed();
  int visible = 0;
  for (int row = 0; row < _paramTable->rowCount(); ++row)
  {
    const QTableWidgetItem* nameItem = _paramTable->item(row, 0);
    const bool match = needle.isEmpty() ||
                       (nameItem && nameItem->text().contains(needle, Qt::CaseInsensitive));
    _paramTable->setRowHidden(row, !match);
    visible += match ? 1 : 0;
  }

  if (needle.isEmpty())
  {
    _paramCountLabel->setText(QString("%1 parameters").arg(_paramTable->rowCount()));
  }
  else
  {
    _paramCountLabel->setText(QString("%1 of %2 parameters").arg(visible).arg(_paramTable->rowCount()));
  }
}

void ULogViewerWindow::onExportParamsClicked()
{
  if (!_parser || _parser->parameters().empty())
  {
    QMessageBox::information(this, "Export Parameters", "The loaded log contains no parameters.");
    return;
  }

  const QString suggested = _fileLabel->text().section('.', 0, 0) + "_params.txt";
  const QString path = QFileDialog::getSaveFileName(this, "Export parameters", suggested,
                                                    "Text files (*.txt);;All files (*)");
  if (path.isEmpty())
  {
    return;
  }

  std::vector<LogSource::Parameter> params = _parser->parameters();
  std::sort(params.begin(), params.end(),
            [](const LogSource::Parameter& a, const LogSource::Parameter& b) { return a.name < b.name; });

  // Name-padded columns, one parameter per line - the whole point is that
  // the file stays diffable against another log's export.
  int nameWidth = 0;
  for (const LogSource::Parameter& param : params)
  {
    nameWidth = std::max(nameWidth, static_cast<int>(param.name.size()));
  }

  QString text;
  text += QString("# Parameters from %1\n").arg(_fileLabel->text());
  text += QString("# %1 parameters\n").arg(params.size());
  for (const LogSource::Parameter& param : params)
  {
    text += QString("%1 %2\n")
                .arg(QString::fromStdString(param.name), -nameWidth)
                .arg(formatParamValue(param));
  }

  QFile out(path);
  if (!out.open(QIODevice::WriteOnly | QIODevice::Text))
  {
    QMessageBox::warning(this, "Export Failed", "Could not write to file:\n" + path);
    return;
  }
  out.write(text.toUtf8());
  out.close();
}

void ULogViewerWindow::populateLogs()
{
  if (!_parser)
  {
    return;
  }

  const auto& logs = _parser->logs();
  _logTable->setRowCount(static_cast<int>(logs.size()));

  // A telemetry log timestamps its messages with wall-clock time, so the
  // column holds dates there and seconds-since-boot everywhere else; the
  // header says which.
  const bool absolute = !logs.empty() && isAbsoluteTime(logs.front().timestamp);
  _logTable->setHorizontalHeaderLabels({ absolute ? "Time (local)" : "Time (s)", "Level", "Message" });

  for (int row = 0; row < static_cast<int>(logs.size()); ++row)
  {
    const LogSource::MessageLog& log = logs[static_cast<size_t>(row)];

    QString timeText;
    QString timeTooltip;
    if (isAbsoluteTime(log.timestamp))
    {
      timeText = QDateTime::fromMSecsSinceEpoch(static_cast<qint64>(log.timestamp / 1000))
                     .toString("yyyy-MM-dd hh:mm:ss.zzz");
      // The elapsed time is still what lines a message up with the plots,
      // whose X axis starts at zero.
      timeTooltip = QString("%1 s into the log")
                        .arg((static_cast<double>(log.timestamp) - _logStartUsec) / 1e6, 0, 'f', 3);
    }
    else
    {
      timeText = QString::number(log.timestamp / 1e6, 'f', 3);
    }

    auto* timeItem = new QTableWidgetItem(timeText);
    timeItem->setFlags(timeItem->flags() & ~Qt::ItemIsEditable);
    if (!timeTooltip.isEmpty())
    {
      timeItem->setToolTip(timeTooltip);
    }
    _logTable->setItem(row, kLogColumnTime, timeItem);

    auto* levelItem = new QTableWidgetItem(LogSource::MessageLog::levelName(log.level));
    levelItem->setFlags(levelItem->flags() & ~Qt::ItemIsEditable);
    _logTable->setItem(row, kLogColumnLevel, levelItem);

    auto* messageItem = new QTableWidgetItem(QString::fromStdString(log.message));
    messageItem->setFlags(messageItem->flags() & ~Qt::ItemIsEditable);
    _logTable->setItem(row, kLogColumnMessage, messageItem);
  }
}

void ULogViewerWindow::onMapSourceChanged(int index)
{
  if (index < 0)
  {
    return;
  }
  _map->setMapSource(static_cast<ULogMapWidget::MapSource>(_mapSourceCombo->itemData(index).toInt()));
}

void ULogViewerWindow::populateAnalysis()
{
  // Nothing to show until the tab has been unlocked, and no point paying
  // for the analysis either - it is re-run from the unlock itself.
  if (!_parser || !_analysisUnlocked)
  {
    return;
  }

  // Every check is written against a flight log's onboard topics, none of
  // which a telemetry log has - it carries what was downlinked, at a few
  // Hz, under MAVLink's names. Running them anyway would produce a report
  // of nothing but "no data", which reads as a finding about the flight.
  if (_sourceFormat == "MCAP")
  {
    _reportView->setPlainText("Use Plot for MCAP signals and Info for import details. "
                              "The onboard flight checks require a ULog or DataFlash log.");
    _reportSummaryLabel->setText("MCAP - no onboard flight analysis.");
    return;
  }
  if (_sourceFormat == "telemetry")
  {
    _report = loganalysis::Report();
    _reportView->setPlainText("Analysis is not available for MAVLink telemetry logs (.tlog): the checks read the "
                              "autopilot's own logged topics, which a downlinked telemetry stream does not carry.\n\n"
                              "The Plot, Trajectory and Replay tabs work on this log as usual.");
    _exportReportButton->setEnabled(false);
    _exportWordButton->setEnabled(false);
    _reportSummaryLabel->setText("Telemetry log - no analysis.");
    return;
  }

  _report = loganalysis::analyse(*_parser, _logStartUsec, QFileInfo(_fileLabel->text()).fileName());
  loganalysis::fillDocument(*_reportView->document(), _report);
  _exportReportButton->setEnabled(true);
  _exportWordButton->setEnabled(true);
  _reportSummaryLabel->setText(QString("Overall: %1  |  %2 critical, %3 warning, %4 ok, %5 without data")
                                    .arg(loganalysis::severityName(_report.overall))
                                    .arg(_report.criticalCount)
                                    .arg(_report.warningCount)
                                    .arg(_report.okCount)
                                    .arg(_report.noDataCount));
}

logcsv::Selection ULogViewerWindow::selectedTopicsForCsv() const
{
  logcsv::Selection selection;
  for (QTreeWidgetItem* item : _curveTree->selectedItems())
  {
    if (_vioRuns.count((item->parent() ? item->parent() : item)->text(0).toStdString()))
      continue;
    const QString curveName = item->data(0, kRoleCurveName).toString();
    if (curveName.isEmpty())
    {
      // A topic row. The whole topic goes, and an empty field set says so
      // - which also overrides any individual fields of it picked too.
      const QString topic = item->text(0);
      if (!topic.isEmpty() && topic != "computed")
      {
        selection.topics.insert(topic, QSet<QString>());
      }
      continue;
    }

    // A field row. Derived curves are computed here rather than logged,
    // so there is no topic in the file to write them from.
    if (isDerivedCurve(curveName))
    {
      continue;
    }
    if (!item->parent())
      continue;
    const QString topic = item->parent()->text(0);
    const QString field = curveName.mid(topic.size());

    auto existing = selection.topics.find(topic);
    if (existing == selection.topics.end())
    {
      selection.topics.insert(topic, QSet<QString>{ field });
    }
    else if (!existing->isEmpty())
    {
      // Already narrowed to specific fields - add to them. If the set is
      // empty the whole topic was picked, which subsumes this field.
      existing->insert(field);
    }
  }
  return selection;
}

void ULogViewerWindow::onExportCsvClicked()
{
  if (!_parser)
  {
    return;
  }

  const logcsv::Selection all = logcsv::everything(*_parser);
  const logcsv::Selection selected = selectedTopicsForCsv();

  // How many signals the selection covers, so the choice can say what it
  // would actually write rather than just "selected".
  int selectedFields = 0;
  for (auto it = selected.topics.constBegin(); it != selected.topics.constEnd(); ++it)
  {
    if (it.value().isEmpty())
    {
      const auto series = _parser->timeseries().find(it.key().toStdString());
      selectedFields += (series == _parser->timeseries().end()) ? 0 : static_cast<int>(series->second.data.size());
    }
    else
    {
      selectedFields += it.value().size();
    }
  }

  QDialog dialog(this);
  dialog.setWindowTitle("Export CSV");
  auto* layout = new QVBoxLayout(&dialog);

  auto* allRadio = new QRadioButton(QString("All messages (%1)").arg(all.topics.size()), &dialog);
  auto* selectedRadio = new QRadioButton(
      QString("Only what is selected in the Plot tab's list (%1 message%2, %3 signal%4)")
          .arg(selected.topics.size())
          .arg(selected.topics.size() == 1 ? "" : "s")
          .arg(selectedFields)
          .arg(selectedFields == 1 ? "" : "s"),
      &dialog);
  allRadio->setChecked(true);
  selectedRadio->setEnabled(!selected.isEmpty());
  if (selected.isEmpty())
  {
    selectedRadio->setToolTip("Nothing is selected. Pick messages or signals in the Plot tab's\n"
                              "list on the left (ctrl-click or shift-click for several).");
  }
  layout->addWidget(allRadio);
  layout->addWidget(selectedRadio);

  // The destination is a folder named after the log, inside a parent the
  // user picks - the log's own folder to start with, which is where
  // someone looking for its exports would go first.
  const QString logBaseName = QFileInfo(_loadedPath).completeBaseName();
  QString parentDir = QFileInfo(_loadedPath).absolutePath();

  auto* pathLabel = new QLabel(&dialog);
  pathLabel->setWordWrap(true);
  pathLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
  const auto updatePathLabel = [&]() {
    pathLabel->setText(QString("Folder: %1").arg(QDir(parentDir).filePath(logBaseName)));
  };
  updatePathLabel();

  auto* browseRow = new QHBoxLayout;
  browseRow->addWidget(pathLabel, /*stretch=*/1);
  auto* browseButton = new QPushButton("Change...", &dialog);
  browseRow->addWidget(browseButton);
  connect(browseButton, &QPushButton::clicked, &dialog, [&]() {
    const QString chosen = QFileDialog::getExistingDirectory(&dialog, "Folder to export into", parentDir);
    if (!chosen.isEmpty())
    {
      parentDir = chosen;
      updatePathLabel();
    }
  });
  layout->addSpacing(8);
  layout->addLayout(browseRow);

  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  buttons->button(QDialogButtonBox::Ok)->setText("Export");
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  layout->addWidget(buttons);

  if (dialog.exec() != QDialog::Accepted)
  {
    return;
  }

  const logcsv::Selection& chosen = selectedRadio->isChecked() ? selected : all;
  if (chosen.isEmpty())
  {
    QMessageBox::information(this, "Export CSV", "There is nothing to export.");
    return;
  }

  const QString targetDir = QDir(parentDir).filePath(logBaseName);

  QProgressDialog progress(QString("Exporting %1 message(s)...").arg(chosen.topics.size()), "Cancel", 0,
                           chosen.topics.size(), this);
  progress.setWindowModality(Qt::WindowModal);
  // Shown straight away: a big log spends long enough in here that a
  // window with no feedback looks like a hang.
  progress.setMinimumDuration(0);
  progress.setValue(0);

  const logcsv::Result result =
      logcsv::exportToDirectory(*_parser, _logStartUsec, targetDir, chosen,
                                [&progress](int done, int total, const QString& topic) {
                                  progress.setMaximum(total);
                                  progress.setValue(done);
                                  if (!topic.isEmpty())
                                  {
                                    progress.setLabelText(QString("Exporting %1...").arg(topic));
                                  }
                                  QApplication::processEvents();
                                  return !progress.wasCanceled();
                                });
  progress.close();

  if (!result.error.isEmpty())
  {
    QMessageBox::warning(this, "Export Failed",
                         QString("%1\n\n%2 file(s) were written before it stopped.")
                             .arg(result.error)
                             .arg(result.filesWritten));
    return;
  }
  if (result.cancelled)
  {
    QMessageBox::information(this, "Export CSV",
                             QString("Cancelled after %1 file(s).\n\nThey are in:\n%2")
                                 .arg(result.filesWritten)
                                 .arg(targetDir));
    return;
  }

  QString message = QString("%1 file(s), %2 row(s).\n\nFolder:\n%3")
                        .arg(result.filesWritten)
                        .arg(result.rowsWritten)
                        .arg(targetDir);
  if (!result.skipped.isEmpty())
  {
    // Named rather than counted: a topic that produced no file is
    // something the user asked for and did not get.
    QStringList shown = result.skipped.mid(0, 10);
    if (result.skipped.size() > shown.size())
    {
      shown.append(QString("... and %1 more").arg(result.skipped.size() - shown.size()));
    }
    message += QString("\n\nSkipped (no samples): %1").arg(shown.join(", "));
  }
  QMessageBox::information(this, "Export CSV", message);
}

void ULogViewerWindow::onExportFolderPlotsClicked()
{
  // The folder comes first, and nothing is required before it: this
  // exports logs that are not open, so making it depend on one being open
  // - or on a selection having been made in a tab the user may never have
  // visited - only puts a locked door in front of the feature.
  const QString startIn = _loadedPath.isEmpty() ? QString() : QFileInfo(_loadedPath).absolutePath();
  const QString folder = QFileDialog::getExistingDirectory(this, "Folder of logs to plot", startIn);
  if (folder.isEmpty())
  {
    return;
  }

  const QStringList logs = logbatch::findLogFiles(folder);
  if (logs.isEmpty())
  {
    QMessageBox::warning(this, "No Logs Found",
                         QString("No .ulg, .bin, .tlog or .mcap files in:\n%1").arg(folder));
    return;
  }

  // What is picked in the Plot tab's list, if anything, becomes the
  // starting point - so the tree stays the quick way to set this up
  // without being the only way.
  const logcsv::Selection treeSelection = selectedTopicsForCsv();

  QApplication::setOverrideCursor(Qt::WaitCursor);
  QString listedFrom;
  logbatch::MessageFields available = logbatch::listSignals(logs, &listedFrom);
  QApplication::restoreOverrideCursor();
  if (available.isEmpty())
  {
    QMessageBox::warning(this, "No Logs Could Be Read",
                         QString("None of the %1 log file(s) in this folder could be opened:\n%2")
                             .arg(logs.size())
                             .arg(folder));
    return;
  }
  // A signal picked in the tree that the sampled log does not carry is
  // still offered - the tree is describing a log too, just another one.
  for (auto it = treeSelection.topics.constBegin(); it != treeSelection.topics.constEnd(); ++it)
  {
    QStringList& fields = available[it.key()];
    for (const QString& field : it.value())
    {
      if (!fields.contains(field))
      {
        fields << field;
      }
    }
  }

  // --- choose the signals ---------------------------------------------
  QDialog chooser(this);
  chooser.setWindowTitle("Plot Folder to PDF");
  auto* chooserLayout = new QVBoxLayout(&chooser);
  chooserLayout->addWidget(new QLabel(QString("%1 log file%2 in %3")
                                          .arg(logs.size())
                                          .arg(logs.size() == 1 ? "" : "s")
                                          .arg(QDir::toNativeSeparators(folder)),
                                      &chooser));
  chooserLayout->addWidget(
      new QLabel(QString("Signals listed from %1. Tick a message for all of it, or open it and tick\n"
                          "individual signals. Each log becomes one section of the PDF.\n\n"
                          "The Figure column says which pair of axes a signal is drawn on: every\n"
                          "message starts on one of its own, and giving two of them the same number\n"
                          "puts them together. Click a number to change it - set it on a message to\n"
                          "move all of its signals, or on a single signal to move just that one.")
                     .arg(listedFrom),
                 &chooser));

  auto* signalSearch = new QLineEdit(&chooser);
  signalSearch->setPlaceholderText("Filter messages and signals - e.g. esc_temperature");
  chooserLayout->addWidget(signalSearch);

  // Two levels, both checkable: a message and the signals inside it. PX4
  // packs a whole ESC bank into one esc_status message, so "plot the four
  // esc_temperature signals" is only sayable at the field level - naming
  // the message would draw all sixty-odd of its fields on one pair of
  // axes.
  auto* signalTree = new QTreeWidget(&chooser);
  signalTree->setColumnCount(2);
  signalTree->setHeaderLabels({ "Message / signal", "Figure" });
  signalTree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  signalTree->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
  signalTree->setSelectionMode(QAbstractItemView::NoSelection);
  signalTree->setUniformRowHeights(true);
  signalTree->setItemDelegateForColumn(0, new NoEditDelegate(signalTree));
  signalTree->setItemDelegateForColumn(1, new FigureNumberDelegate(signalTree));
  // One click into the number, rather than a double-click nobody would
  // guess at - the column is only useful if it is visibly editable.
  signalTree->setEditTriggers(QAbstractItemView::CurrentChanged | QAbstractItemView::SelectedClicked |
                              QAbstractItemView::DoubleClicked | QAbstractItemView::EditKeyPressed);

  // Every message starts on a figure of its own, numbered in the order
  // they are listed. Unticked ones are numbered too, so ticking one later
  // still gives it its own figure rather than dropping it onto someone
  // else's. Gaps are closed up when the figures are built, so the numbers
  // here only have to say what shares with what.
  int nextFigure = 0;
  for (auto it = available.constBegin(); it != available.constEnd(); ++it)
  {
    const QSet<QString> picked = treeSelection.topics.value(it.key());
    const bool wholeTopic = treeSelection.topics.contains(it.key()) && picked.isEmpty();
    const QString figureText = QString::number(++nextFigure);

    auto* topicItem = new QTreeWidgetItem(signalTree, QStringList{ it.key(), figureText });
    topicItem->setFlags(topicItem->flags() | Qt::ItemIsUserCheckable | Qt::ItemIsEditable);
    topicItem->setData(0, Qt::UserRole, it.key());
    topicItem->setTextAlignment(1, Qt::AlignCenter);

    int checkedFields = 0;
    QStringList fields = it.value();
    fields.sort();
    for (const QString& field : fields)
    {
      auto* fieldItem = new QTreeWidgetItem(topicItem, QStringList{ field.mid(1), figureText });
      fieldItem->setFlags(fieldItem->flags() | Qt::ItemIsUserCheckable | Qt::ItemIsEditable);
      fieldItem->setData(0, Qt::UserRole, field);  // keeps the leading '/'
      fieldItem->setTextAlignment(1, Qt::AlignCenter);
      const bool on = wholeTopic || picked.contains(field);
      fieldItem->setCheckState(0, on ? Qt::Checked : Qt::Unchecked);
      checkedFields += on ? 1 : 0;
    }
    topicItem->setCheckState(0, checkedFields == 0
                                    ? Qt::Unchecked
                                    : (checkedFields == topicItem->childCount() ? Qt::Checked : Qt::PartiallyChecked));
  }
  chooserLayout->addWidget(signalTree, /*stretch=*/1);

  // The figure numbers a message's signals are spread over, as the
  // message's own cell shows them: one number, or the list of them.
  const auto figuresOf = [](const QTreeWidgetItem* topicItem) {
    QStringList numbers;
    for (int f = 0; f < topicItem->childCount(); ++f)
    {
      const QString text = topicItem->child(f)->text(1);
      if (!numbers.contains(text))
      {
        numbers << text;
      }
    }
    std::sort(numbers.begin(), numbers.end(),
              [](const QString& a, const QString& b) { return a.toInt() < b.toInt(); });
    return numbers;
  };

  // Which part of each log to plot. The whole of it unless asked
  // otherwise; a range is in seconds from each log's own start - the
  // clock the figures' X axis shows - and applies to every log alike.
  auto* timeRow = new QHBoxLayout;
  auto* wholeLogCheck = new QCheckBox("Whole log", &chooser);
  wholeLogCheck->setChecked(true);
  wholeLogCheck->setToolTip("Untick to plot only part of each log");
  timeRow->addWidget(wholeLogCheck);
  timeRow->addSpacing(12);
  const auto makeTimeBox = [&chooser]() {
    auto* box = new QDoubleSpinBox(&chooser);
    box->setRange(0.0, 1e6);
    box->setDecimals(1);
    box->setSingleStep(10.0);
    box->setSuffix(" s");
    box->setEnabled(false);
    return box;
  };
  auto* fromBox = makeTimeBox();
  fromBox->setToolTip("Seconds from the start of each log");
  auto* toBox = makeTimeBox();
  // 0 is shown as words: a log's length is not known here, and "to the
  // end" is what a range that only trims the start wants.
  toBox->setSpecialValueText("end of log");
  toBox->setToolTip("Seconds from the start of each log - 0 runs to the end of it");
  timeRow->addWidget(new QLabel("From", &chooser));
  timeRow->addWidget(fromBox);
  timeRow->addWidget(new QLabel("to", &chooser));
  timeRow->addWidget(toBox);
  timeRow->addStretch(1);
  chooserLayout->addLayout(timeRow);

  auto* countLabel = new QLabel(&chooser);
  chooserLayout->addWidget(countLabel);

  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &chooser);
  // Ticking every signal in a log is hundreds of figures, so the bulk
  // action offered is the safe one.
  auto* clearButton = buttons->addButton("Untick All", QDialogButtonBox::ResetRole);
  buttons->button(QDialogButtonBox::Ok)->setText("Plot");
  connect(buttons, &QDialogButtonBox::accepted, &chooser, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &chooser, &QDialog::reject);
  chooserLayout->addWidget(buttons);

  const auto updateCount = [&]() {
    int messages = 0;
    // Not "signals": Qt's moc turns that word into `public:`.
    int signalCount = 0;
    for (int t = 0; t < signalTree->topLevelItemCount(); ++t)
    {
      const QTreeWidgetItem* topicItem = signalTree->topLevelItem(t);
      int checked = 0;
      for (int f = 0; f < topicItem->childCount(); ++f)
      {
        checked += (topicItem->child(f)->checkState(0) == Qt::Checked) ? 1 : 0;
      }
      messages += (checked > 0) ? 1 : 0;
      signalCount += checked;
    }
    // Figures are counted from the numbers actually in use, since two
    // messages sharing one are one figure and a message split over two
    // is two.
    QSet<int> figureNumbers;
    for (int t = 0; t < signalTree->topLevelItemCount(); ++t)
    {
      const QTreeWidgetItem* topicItem = signalTree->topLevelItem(t);
      for (int f = 0; f < topicItem->childCount(); ++f)
      {
        if (topicItem->child(f)->checkState(0) == Qt::Checked)
        {
          figureNumbers.insert(topicItem->child(f)->text(1).toInt());
        }
      }
    }
    // A range that ends before it starts would plot nothing from any log.
    const bool rangeValid = wholeLogCheck->isChecked() || toBox->value() <= 0.0 || toBox->value() > fromBox->value();
    countLabel->setText(QString("%1 signal%2 across %3 message%4 - %5 figure%6 per log%7")
                            .arg(signalCount)
                            .arg(signalCount == 1 ? "" : "s")
                            .arg(messages)
                            .arg(messages == 1 ? "" : "s")
                            .arg(figureNumbers.size())
                            .arg(figureNumbers.size() == 1 ? "" : "s")
                            .arg(rangeValid ? QString() : QString(" - the time range ends before it starts")));
    buttons->button(QDialogButtonBox::Ok)->setEnabled(!figureNumbers.isEmpty() && rangeValid);
  };

  connect(wholeLogCheck, &QCheckBox::toggled, &chooser, [&](bool whole) {
    fromBox->setEnabled(!whole);
    toBox->setEnabled(!whole);
    updateCount();
  });
  connect(fromBox, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &chooser, [&]() { updateCount(); });
  connect(toBox, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &chooser, [&]() { updateCount(); });

  // Ticking a message ticks its signals; ticking signals drives the
  // message's own box back to checked/part-checked/clear. The guard stops
  // each of those from re-entering through the other.
  bool syncing = false;
  connect(signalTree, &QTreeWidget::itemChanged, &chooser, [&](QTreeWidgetItem* item, int column) {
    if (syncing)
    {
      return;
    }
    syncing = true;
    if (column == 1)
    {
      // A number set on a message moves all of its signals; one set on a
      // signal moves only that one, and the message then shows the list
      // of figures its signals are spread over.
      if (item->childCount() > 0)
      {
        for (int f = 0; f < item->childCount(); ++f)
        {
          item->child(f)->setText(1, item->text(1));
        }
      }
      else if (QTreeWidgetItem* topicItem = item->parent())
      {
        topicItem->setText(1, figuresOf(topicItem).join(", "));
      }
      syncing = false;
      updateCount();
      return;
    }
    if (item->childCount() > 0)
    {
      const Qt::CheckState state = item->checkState(0);
      if (state != Qt::PartiallyChecked)
      {
        for (int f = 0; f < item->childCount(); ++f)
        {
          item->child(f)->setCheckState(0, state);
        }
      }
    }
    else if (QTreeWidgetItem* topicItem = item->parent())
    {
      int checked = 0;
      for (int f = 0; f < topicItem->childCount(); ++f)
      {
        checked += (topicItem->child(f)->checkState(0) == Qt::Checked) ? 1 : 0;
      }
      topicItem->setCheckState(0, checked == 0 ? Qt::Unchecked
                                               : (checked == topicItem->childCount() ? Qt::Checked
                                                                                     : Qt::PartiallyChecked));
    }
    syncing = false;
    updateCount();
  });

  connect(clearButton, &QPushButton::clicked, &chooser, [signalTree]() {
    for (int t = 0; t < signalTree->topLevelItemCount(); ++t)
    {
      signalTree->topLevelItem(t)->setCheckState(0, Qt::Unchecked);
    }
  });

  // Matching a message shows all of it; matching a signal shows that
  // signal under its message, and opens the message so it can be seen -
  // typing "esc_temperature" is meant to leave exactly the four of them
  // on screen.
  connect(signalSearch, &QLineEdit::textChanged, &chooser, [signalTree](const QString& text) {
    const QString needle = text.trimmed();
    for (int t = 0; t < signalTree->topLevelItemCount(); ++t)
    {
      QTreeWidgetItem* topicItem = signalTree->topLevelItem(t);
      if (needle.isEmpty())
      {
        topicItem->setHidden(false);
        topicItem->setExpanded(false);
        for (int f = 0; f < topicItem->childCount(); ++f)
        {
          topicItem->child(f)->setHidden(false);
        }
        continue;
      }
      const bool topicMatches = topicItem->text(0).contains(needle, Qt::CaseInsensitive);
      int visibleFields = 0;
      for (int f = 0; f < topicItem->childCount(); ++f)
      {
        QTreeWidgetItem* fieldItem = topicItem->child(f);
        const bool show = topicMatches || fieldItem->text(0).contains(needle, Qt::CaseInsensitive);
        fieldItem->setHidden(!show);
        visibleFields += show ? 1 : 0;
      }
      topicItem->setHidden(!topicMatches && visibleFields == 0);
      topicItem->setExpanded(!topicMatches && visibleFields > 0);
    }
  });

  updateCount();
  ScreenScaling::applyPreferredSize(&chooser, 620, 660);
  if (chooser.exec() != QDialog::Accepted)
  {
    return;
  }

  // Grouped by the figure number each signal carries. A QMap so the
  // figures come out in number order, and so the gaps left by unticked
  // messages close up: what the numbers say is which signals share a
  // pair of axes, not where the figure lands in the document.
  QMap<int, QVector<logbatch::SignalRef>> byFigure;
  for (int t = 0; t < signalTree->topLevelItemCount(); ++t)
  {
    const QTreeWidgetItem* topicItem = signalTree->topLevelItem(t);
    const QString topic = topicItem->data(0, Qt::UserRole).toString();

    QVector<QPair<int, QString>> ticked;  // figure number, field
    QSet<int> numbers;
    for (int f = 0; f < topicItem->childCount(); ++f)
    {
      const QTreeWidgetItem* fieldItem = topicItem->child(f);
      if (fieldItem->checkState(0) == Qt::Checked)
      {
        const int number = fieldItem->text(1).toInt();
        ticked.append({ number, fieldItem->data(0, Qt::UserRole).toString() });
        numbers.insert(number);
      }
    }
    if (ticked.isEmpty())
    {
      continue;
    }

    // A message wholly ticked onto one figure is recorded as the message
    // itself rather than as a list of its fields: that is what resolves
    // per log (so a log with an extra field plots it) and what skips the
    // message's own timestamp columns.
    if (ticked.size() == topicItem->childCount() && numbers.size() == 1)
    {
      byFigure[*numbers.constBegin()].append({ topic, QString() });
      continue;
    }
    for (const auto& [number, field] : ticked)
    {
      byFigure[number].append({ topic, field });
    }
  }

  logbatch::Options options;
  if (!wholeLogCheck->isChecked())
  {
    options.fromSec = fromBox->value();
    options.toSec = toBox->value();
  }
  for (auto it = byFigure.constBegin(); it != byFigure.constEnd(); ++it)
  {
    logbatch::Figure figure;
    figure.sources = it.value();  // titled from the messages it holds
    options.figures.append(figure);
  }

  const QString suggested = QDir(folder).filePath(QFileInfo(folder).fileName() + "_plots.pdf");
  const QString path = QFileDialog::getSaveFileName(
      this,
      QString("Plot %1 log%2, %3 figure%4 each")
          .arg(logs.size())
          .arg(logs.size() == 1 ? "" : "s")
          .arg(options.figures.size())
          .arg(options.figures.size() == 1 ? "" : "s"),
      suggested, "PDF report (*.pdf)");
  if (path.isEmpty())
  {
    return;
  }

  // Parsing a folder of logs takes long enough - a single .ulg can be
  // over 100 MB - that it has to be interruptible and has to say which
  // file it is on.
  QProgressDialog progress(QString("Plotting %1 logs...").arg(logs.size()), "Cancel", 0, logs.size(), this);
  progress.setWindowModality(Qt::WindowModal);
  progress.setMinimumDuration(0);
  progress.setValue(0);

  const logbatch::Result result =
      logbatch::exportFolderPdf(logs, path, folder, options, [&](int done, int total, const QString& name) {
        progress.setMaximum(total);
        progress.setValue(done);
        progress.setLabelText(QString("Plotting %1 (%2 of %3)...").arg(name).arg(done + 1).arg(total));
        QApplication::processEvents();
        return !progress.wasCanceled();
      });
  progress.setValue(logs.size());

  if (!result.error.isEmpty())
  {
    QMessageBox::warning(this, "Export Failed", result.error);
    return;
  }

  QString message = QString("%1 figure%2 from %3 of %4 log%5 written to:\n%6")
                        .arg(result.figuresDrawn)
                        .arg(result.figuresDrawn == 1 ? "" : "s")
                        .arg(result.filesDrawn)
                        .arg(logs.size())
                        .arg(logs.size() == 1 ? "" : "s")
                        .arg(path);
  if (result.cancelled)
  {
    message.prepend("Cancelled - what had been plotted was kept.\n\n");
  }
  if (!result.skipped.isEmpty())
  {
    // Named rather than counted: "3 skipped" leaves the user to work out
    // which three and why.
    QStringList shown = result.skipped.mid(0, 12);
    if (result.skipped.size() > shown.size())
    {
      shown << QString("... and %1 more").arg(result.skipped.size() - shown.size());
    }
    message += QString("\n\nSkipped:\n  %1").arg(shown.join("\n  "));
  }
  QMessageBox::information(this, "Folder Plotted", message);
}

void ULogViewerWindow::onExportReportClicked()
{
  if (_report.sections.isEmpty())
  {
    return;
  }
  const QString suggested = QFileInfo(_fileLabel->text()).completeBaseName() + "_report.pdf";
  const QString path =
      QFileDialog::getSaveFileName(this, "Export analysis report", suggested, "PDF report (*.pdf)");
  if (path.isEmpty())
  {
    return;
  }

  QApplication::setOverrideCursor(Qt::WaitCursor);
  QString error;
  const bool ok = loganalysis::writeReportPdf(_report, path, &error);
  QApplication::restoreOverrideCursor();
  if (!ok)
  {
    QMessageBox::warning(this, "Export Failed", error);
  }
}

void ULogViewerWindow::onExportWordClicked()
{
  if (_report.sections.isEmpty())
  {
    return;
  }
  const QString suggested = QFileInfo(_fileLabel->text()).completeBaseName() + "_report.docx";
  const QString path =
      QFileDialog::getSaveFileName(this, "Export analysis report", suggested, "Word document (*.docx)");
  if (path.isEmpty())
  {
    return;
  }

  QApplication::setOverrideCursor(Qt::WaitCursor);
  QString error;
  const bool ok = loganalysis::writeReportDocx(_report, path, &error);
  QApplication::restoreOverrideCursor();
  if (!ok)
  {
    QMessageBox::warning(this, "Export Failed", error);
  }
}

void ULogViewerWindow::populateTrajectory()
{
  if (!_parser)
  {
    return;
  }

  // Both the map and the replay draw the same fixes, so the per-format
  // GPS topic handling lives in ULogReplayTrack and is done once per file.
  const QVector<ULogGpsFix>& track = _replayTrack.fixes();
  const int rejected = _replayTrack.rejectedFixes();

  if (track.isEmpty())
  {
    _trackInfoLabel->setText(_replayTrack.positionTopic().isEmpty()
                                  ? QString("This log has no GPS topic.")
                                  : QString("No 3D fixes in %1 (%2 samples rejected).")
                                        .arg(_replayTrack.positionTopic())
                                        .arg(rejected));
    return;
  }

  double distanceKm = 0.0;
  double altMin = track.first().altMeters;
  double altMax = altMin;
  for (int i = 1; i < track.size(); ++i)
  {
    // Equirectangular approximation - plenty for a flight-sized path.
    const double meanLat = (track[i].lat + track[i - 1].lat) / 2.0 * PI / 180.0;
    const double dLat = (track[i].lat - track[i - 1].lat) * PI / 180.0;
    const double dLon = (track[i].lon - track[i - 1].lon) * PI / 180.0 * std::cos(meanLat);
    distanceKm += 6371.0 * std::sqrt(dLat * dLat + dLon * dLon);
    altMin = std::min(altMin, track[i].altMeters);
    altMax = std::max(altMax, track[i].altMeters);
  }

  _map->setTrack(track);
  _trackInfoLabel->setText(QString("%1 fixes (%2 rejected) | %3 km | alt %4-%5 m")
                                .arg(track.size())
                                .arg(rejected)
                                .arg(distanceKm, 0, 'f', 2)
                                .arg(altMin, 0, 'f', 1)
                                .arg(altMax, 0, 'f', 1));
}

void ULogViewerWindow::onLogSearchChanged(const QString& text)
{
  applyLogFilter(text);
}

void ULogViewerWindow::applyLogFilter(const QString& text)
{
  const QString needle = text.trimmed().toLower();

  for (int row = 0; row < _logTable->rowCount(); ++row)
  {
    const bool matches = needle.isEmpty() ||
                          _logTable->item(row, kLogColumnMessage)->text().toLower().contains(needle) ||
                          _logTable->item(row, kLogColumnLevel)->text().toLower().contains(needle);
    _logTable->setRowHidden(row, !matches);
  }
}
