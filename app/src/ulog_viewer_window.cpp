#include "ulog_viewer_window.h"

#include "screen_scaling.h"
#include "ulog_plot_grid.h"
#include "ulog_plot_tabs.h"
#include "ulog_map_widget.h"
#include "ulog_replay_panel.h"
#include "log_report.h"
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
#include <QComboBox>
#include <QCryptographicHash>
#include <QDateTime>
#include <QInputDialog>
#include <QTextBrowser>
#include <QDrag>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QMessageBox>
#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
enum
{
  kLogColumnTime = 0,
  kLogColumnLevel,
  kLogColumnMessage,
};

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

// ULog LOGGING level bytes are syslog levels (0=EMERG .. 7=DEBUG); see
// ulog_message_logging_s::log_level in ulog_messages.h.
QString logLevelName(char level)
{
  switch (level)
  {
    case '0': return "EMERGENCY";
    case '1': return "ALERT";
    case '2': return "CRITICAL";
    case '3': return "ERROR";
    case '4': return "WARNING";
    case '5': return "NOTICE";
    case '6': return "INFO";
    case '7': return "DEBUG";
    default: return QString("LEVEL %1").arg(static_cast<int>(level));
  }
}

// Curves are identified by "<topic><field>", where the parser's field
// names already start with '/' (e.g. "battery_status" + "/voltage_v").
constexpr int kRoleCurveName = Qt::UserRole + 1;

// Passphrase for the hidden Analysis tab, stored as a SHA-256 digest so
// the word itself is not sitting in the binary for `strings` to find.
// This gates a tab, it is not security: anyone with the binary can patch
// the check out.
const char* const kAnalysisUnlockHash = "5dbfe72ef778b723fa50b8426484ff515ddde9d2defe2f75ae0fc575ae7d993f";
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
  setWindowTitle("ULog Viewer");
  setWindowFlag(Qt::Window);
  // Desktop size, clamped to the screen if it does not fit (and kept
  // as-is if the screen cannot be measured) - see screen_scaling.h.
  ScreenScaling::applyPreferredSize(this, 1280, 760);

  auto* outerLayout = new QVBoxLayout(this);

  auto* topRow = new QHBoxLayout;
  _openButton = new QPushButton("Open Log File...", this);
  connect(_openButton, &QPushButton::clicked, this, &ULogViewerWindow::onOpenFileClicked);
  topRow->addWidget(_openButton);
  _fileLabel = new QLabel("No file loaded.", this);
  _fileLabel->installEventFilter(this);  // hidden Properties tab - eventFilter()
  topRow->addWidget(_fileLabel, /*stretch=*/1);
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
  auto* clearButton = new QPushButton("Clear All Curves", rightPane);
  plotToolbar->addWidget(splitHButton);
  plotToolbar->addWidget(splitVButton);
  plotToolbar->addWidget(fitButton);
  plotToolbar->addWidget(clearButton);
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

  _plotTabs = new ULogPlotTabs(rightPane);
  rightLayout->addWidget(_plotTabs, /*stretch=*/1);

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
                                "Untick \"Show plots\" in the Replay tab to bring them back here.",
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

  _trackInfoLabel = new QLabel("No GPS track loaded.", mapTab);
  mapToolbar->addWidget(_trackInfoLabel, /*stretch=*/1);
  mapLayout->addLayout(mapToolbar);

  _map = new ULogMapWidget(mapTab);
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
  infoTabLayout->addWidget(_infoTable);
  tabs->addTab(infoTab, "Info");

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
                                   "Flight logs (*.ulg *.bin *.BIN);;PX4 ULog (*.ulg);;"
                                   "ArduPilot dataflash (*.bin *.BIN);;All files (*)");
  if (path.isEmpty())
  {
    return;
  }
  loadFile(path);
}

void ULogViewerWindow::loadFile(const QString& path)
{
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly))
  {
    QMessageBox::warning(this, "Open Failed", "Could not open file:\n" + path);
    return;
  }
  const QByteArray bytes = file.readAll();

  QApplication::setOverrideCursor(Qt::WaitCursor);

  _fileBytes.assign(bytes.begin(), bytes.end());

  // Keep the plot layout across the load: the cached ULogCurveData belong
  // to the parser that is about to go away, so the plots have to be torn
  // down, but the arrangement and the curve names are re-applied against
  // the new log once it is open. Switching logs to compare the same
  // signals is the common case, and rebuilding the plots by hand each
  // time is the tedious part of it.
  const QJsonArray previousLayout = captureLayout();
  _plotTabs->resetToSingleTab();
  _curveCache.clear();
  _curveTree->clear();
  _infoTable->setRowCount(0);
  _paramTable->setRowCount(0);
  _paramSearch->clear();
  _fileLabelClicks = 0;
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
  const bool isDataflash = DataflashParser::looksLikeDataflash(_fileBytes.data(), _fileBytes.size());
  try
  {
    // parseData=true: the Plot tab needs the actual timeseries. The
    // expensive part of a large log was never parsing (~60ms for 25MB)
    // but drawing every sample - see ULogPlotWidget::decimate().
    if (isDataflash)
    {
      _parser = std::make_unique<DataflashParser>(_fileBytes.data(), _fileBytes.size(), /*parseData=*/true);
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
                             .arg(isDataflash ? "dataflash" : "ULog")
                             .arg(e.what()));
    _fileLabel->setText("No file loaded.");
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

  // Built before the tabs are populated: the Trajectory map draws the
  // fixes it collects, and the Replay tab plays them back.
  _replayTrack.build(*_parser, _logStartUsec);
  _replayPanel->setTrack(&_replayTrack);

  _fileLabel->setText(QFileInfo(path).fileName());
  populateCurveTree();
  applyLayout(previousLayout, /*refit=*/true);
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
    const QString topic = QString::fromStdString(topicName);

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
  }
  _curveTree->collapseAll();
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

  // Split "<topic>/<field>" back apart at the first '/' - topic names
  // themselves never contain one (multi-instance topics use ".NN").
  const int slash = curveName.indexOf('/');
  if (slash <= 0)
  {
    return nullptr;
  }
  const std::string topic = curveName.left(slash).toStdString();
  const std::string field = curveName.mid(slash).toStdString();

  const auto tsIt = _parser->timeseries().find(topic);
  if (tsIt == _parser->timeseries().end())
  {
    return nullptr;
  }
  const LogSource::Timeseries& ts = tsIt->second;

  const std::vector<double>* values = nullptr;
  for (const auto& column : ts.data)
  {
    if (column.first == field)
    {
      values = &column.second;
      break;
    }
  }
  if (!values || values->empty() || ts.timestamps.empty())
  {
    return nullptr;
  }

  auto data = std::make_shared<ULogCurveData>();
  const size_t count = std::min(values->size(), ts.timestamps.size());
  data->x.reserve(count);
  data->y.reserve(count);

  double yMin = std::numeric_limits<double>::max();
  double yMax = std::numeric_limits<double>::lowest();

  for (size_t i = 0; i < count; ++i)
  {
    const double t = (static_cast<double>(ts.timestamps[i]) - _logStartUsec) / 1e6;
    const double v = (*values)[i];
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
  out->x.reserve(ys->y.size());
  out->y.reserve(ys->y.size());

  double xLo = std::numeric_limits<double>::max();
  double xHi = std::numeric_limits<double>::lowest();
  double yLo = std::numeric_limits<double>::max();
  double yHi = std::numeric_limits<double>::lowest();

  // The two signals are logged at different rates, so walk the Y series
  // and pick the X sample nearest in time (both share the log's clock).
  for (size_t i = 0; i < ys->x.size(); ++i)
  {
    const double t = ys->x[i];
    auto it = std::lower_bound(xs->x.begin(), xs->x.end(), t);
    size_t idx = static_cast<size_t>(it - xs->x.begin());
    if (idx >= xs->x.size())
    {
      idx = xs->x.size() - 1;
    }
    else if (idx > 0 && (xs->x[idx] - t) > (t - xs->x[idx - 1]))
    {
      --idx;
    }

    const double xv = xs->y[idx];
    const double yv = ys->y[i];
    out->x.push_back(xv);
    out->y.push_back(yv);
    if (std::isfinite(xv))
    {
      xLo = std::min(xLo, xv);
      xHi = std::max(xHi, xv);
    }
    if (std::isfinite(yv))
    {
      yLo = std::min(yLo, yv);
      yHi = std::max(yHi, yv);
    }
  }

  if (out->x.empty())
  {
    return nullptr;
  }
  if (xLo > xHi)
  {
    xLo = 0.0;
    xHi = 1.0;
  }
  if (yLo > yHi)
  {
    yLo = 0.0;
    yHi = 1.0;
  }
  // Unlike a time curve, X is not sorted here - the plot's decimation
  // falls back to drawing every point, which is correct for a trajectory.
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
  plot->setXYCurve(curveNames[1] + "  vs  " + curveNames[0], xy);
}

QJsonArray ULogViewerWindow::captureLayout() const
{
  QJsonArray tabs;
  for (int i = 0; i < _plotTabs->tabCount(); ++i)
  {
    ULogPlotGrid* grid = _plotTabs->gridAt(i);
    if (!grid)
    {
      continue;
    }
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
  // a layout survives both a saved-layout file and a change of log; names
  // the current log does not have are simply skipped.
  auto resolver = [this](const QString& name) { return curveData(name); };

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
  _infoTable->setRowCount(static_cast<int>(info.size()));

  int row = 0;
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
  if (watched == _fileLabel && event->type() == QEvent::MouseButtonRelease)
  {
    const auto* mouseEvent = static_cast<QMouseEvent*>(event);
    if (mouseEvent->button() == Qt::LeftButton && _parser && _tabs->indexOf(_paramTab) < 0)
    {
      if (++_fileLabelClicks >= kPropertiesUnlockClicks)
      {
        const int index = _tabs->indexOf(_infoTable->parentWidget()) + 1;
        _tabs->insertTab(index, _paramTab, "Properties");
        _tabs->setCurrentWidget(_paramTab);
      }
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
  return QWidget::eventFilter(watched, event);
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

  for (int row = 0; row < static_cast<int>(logs.size()); ++row)
  {
    const LogSource::MessageLog& log = logs[static_cast<size_t>(row)];

    auto* timeItem = new QTableWidgetItem(QString::number(log.timestamp / 1e6, 'f', 3));
    timeItem->setFlags(timeItem->flags() & ~Qt::ItemIsEditable);
    _logTable->setItem(row, kLogColumnTime, timeItem);

    auto* levelItem = new QTableWidgetItem(logLevelName(log.level));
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
