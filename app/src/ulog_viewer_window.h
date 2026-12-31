#pragma once

#include <QWidget>
#include <QTreeWidget>
#include <QHash>
#include <QJsonArray>
#include <QPointer>

class QVBoxLayout;
#include <memory>
#include <vector>

#include "dataflash_parser.h"
#include "tlog_parser.h"
#include "log_csv_export.h"
#include "log_source.h"
#include "ulog_parser.h"
#include "ulog_replay_track.h"
#include "log_analysis.h"
#include "ulog_plot_widget.h"
#include "ulog_plot3d_widget.h"
#include "ulog_map_widget.h"

class QTableWidget;
class QLabel;
class QLineEdit;
class QPushButton;
class QCheckBox;
class ULogPlotGrid;
class ULogPlotTabs;
class McapCameraPanel;
class VioHealthPanel;
class VioReplay;
class QToolButton;
class QProgressBar;
class QHBoxLayout;
class ContinuityPanel;
class ULogReplayPanel;
class QTextBrowser;
class QComboBox;
class QTabWidget;

// Curve tree that hands out the drag payload the plots accept. Overriding
// mimeData() is the whole reason for the subclass, so it deliberately has
// no signals/slots of its own (and therefore needs no Q_OBJECT).
class ULogCurveTree : public QTreeWidget
{
public:
  explicit ULogCurveTree(QWidget* parent = nullptr);

protected:
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
  QMimeData* mimeData(const QList<QTreeWidgetItem*>& items) const override;
#else
  QMimeData* mimeData(const QList<QTreeWidgetItem*> items) const override;
#endif
  // A right-button drag of exactly two curves builds an XY plot instead of
  // adding two time curves - PlotJuggler's _newX_modifier path in
  // curvelist_view.cpp.
  void mousePressEvent(QMouseEvent* event) override;
  void startDrag(Qt::DropActions supportedActions) override;

private:
  mutable bool _xyDrag = false;
};

// Standalone flight-log viewer, for PX4 ULog (.ulg), ArduPilot dataflash
// (.bin), QGroundControl telemetry (.tlog) and MCAP (.mcap). All arrive here
// as a LogSource, so the tabs never have to know which one they are
// showing - a tlog plots, maps and replays exactly as a flight log does,
// only from what was downlinked rather than from what was logged onboard.
//
// The "Plot" tab is modeled directly on PlotJuggler: a searchable tree of
// every logged field on the left, a tiled grid of time-synchronized plots
// on the right, curves added by dragging them onto a plot (or
// double-clicking to send them to the selected one), and each plot
// supporting wheel-zoom / drag-pan / rectangle-zoom with a shared time
// tracker. See ULogPlotWidget and ULogPlotGrid.
//
// The "Info" and "Message Logs" tabs show the file's INFO key/value
// properties and its LOGGING (STATUSTEXT-style) messages, as in
// mavftp_gui.py's ULog Viewer.
class ULogViewerWindow : public QWidget
{
  Q_OBJECT
public:
  explicit ULogViewerWindow(QWidget* parent = nullptr);
  void loadFile(const QString& path, bool chooseTopics = true);

private slots:
  void onOpenFileClicked();
  void onLogSearchChanged(const QString& text);
  void onCurveSearchChanged(const QString& text);
  void onCurveActivated(QTreeWidgetItem* item, int column);
  // Turns the timeseries selected in the tree into one derived curve
  // holding their Euclidean norm.
  void onPlotNormClicked();
  // Adds the sum of the selected timeseries as one curve.
  void onPlotSumClicked();
  // Opens the three selected timeseries as one rotatable 3D plot.
  void onPlot3DClicked();
  // Turns the two selected timeseries into one derived atan2(y, x) curve.
  void onPlotAtan2Clicked();
  void onSaveLayoutClicked();
  void onLoadLayoutClicked();
  void onMapSourceChanged(int index);
  void onParamSearchChanged(const QString& text);
  void onExportParamsClicked();
  void onExportCsvClicked();
  // One PDF of plots from every log in a chosen folder - see
  // log_batch_report.h.
  void onExportFolderPlotsClicked();
  void onExportReportClicked();
  void onExportWordClicked();

protected:
  // Counts clicks on the file-name label to reveal the hidden Properties
  // tab - see kPropertiesUnlockClicks.
  bool eventFilter(QObject* watched, QEvent* event) override;

private:
  // Turns an encrypted .ulg back into a plain one, asking for the key the
  // firmware was built with unless one that fits is already known. Returns
  // an empty array when the user cancels or the file cannot be read.
  QByteArray decryptLogFile(const QByteArray& fileBytes, const QString& path);
  // Prompts for the unlock password and saves the decrypted plaintext
  // ULog stream of an encrypted PX4 log as a standard .ulg file.
  void exportDecryptedUlog();
  void populateCurveTree();
  QTreeWidgetItem* addCurveTopic(const QString& topic, const LogSource::Timeseries& ts);
  void setupVioReplay(QHBoxLayout* top, QVBoxLayout* plots);
  void resetVioReplay();
  void runVioReplay();
  void showVioComparison(LogSource::Timeseries series, const QJsonObject& summary);
  void updateVioSummary();
  QPushButton* _vioPeak = nullptr;
  VioReplay* _vioJob = nullptr;
  QToolButton* _vioRun = nullptr;
  QWidget* _vioBar = nullptr;
  QLabel* _vioStatus = nullptr;
  QProgressBar* _vioProgress = nullptr;
  std::map<std::string, LogSource::Timeseries> _vioRuns;
  void populateInfo();
  void populateParameters();
  void populateLogs();
  void applyParamFilter(const QString& text);
  // Builds the flight path from vehicle_gps_position, keeping only fixes
  // with fix_type >= 3 (3D fix) - anything less has no usable position.
  void populateTrajectory();
  // Runs the analysis framework over the loaded log and shows the report.
  void populateAnalysis();
  void applyLogFilter(const QString& text);
  // Topics (and fields within them) currently picked in the curve tree.
  // A selected topic row means the whole topic; selected field rows mean
  // just those signals, plus their topic's timestamps.
  logcsv::Selection selectedTopicsForCsv() const;
  // The plot layout - tabs, tiling, curves, styles - as JSON. Used by the
  // Save/Load Layout buttons and to carry the layout across a file load,
  // since curve names are resolved against whatever log is open.
  QJsonArray captureLayout(bool carryOver = false) const;
  void applyLayout(const QJsonArray& tabs, bool refit);
  // Reports the curves a restored layout named that the open log does not
  // have. They stay attached to their plots, so this explains an empty
  // plot rather than announcing a loss.
  void showMissingCurveNotice(const QStringList& missing);
  void addCurvesToPlot(ULogPlotWidget* plot, const QStringList& curveNames);
  void addXYCurveToPlot(ULogPlotWidget* plot, const QStringList& curveNames);
  // Pairs two time series into one XY curve by matching each sample of the
  // Y signal to the nearest-in-time sample of the X signal.
  std::shared_ptr<const ULogCurveData> buildXYCurve(const QString& xName, const QString& yName);

  // Curves computed from other curves rather than read out of the log:
  //
  //   norm(vehicle_local_position/vx, vy, vz)   sqrt(a^2 + b^2 + ...)
  //   atan2deg(vehicle_local_position/vy, vx)   atan2(y, x) in degrees
  //   atan2(vehicle_local_position/vy, vx)      the same in radians
  //
  // The name is the whole definition (sources after the first drop the
  // topic when they share it), so a derived curve behaves like any other
  // everywhere else: it is cached, dragged, filtered and saved into a
  // layout by name, and curveData() rebuilds it from its sources when
  // that layout is applied to another log.
  static QString makeDerivedName(const QString& function, const QStringList& sources);
  // How buildCombinedCurve() folds its sources together at each instant.
  enum class Combine
  {
    Sum,   // a + b + c, for splitting a total between contributors
    Norm,  // sqrt(a^2 + b^2 + ...)
  };
  // The source curve names, or an empty list if `name` is not a curve of
  // that function.
  static QStringList derivedSources(const QString& function, const QString& name);
  static bool isDerivedCurve(const QString& name);
  // One curve from several, combined sample by sample. Sum and norm differ only
  // in how they fold, so they share the timebase and nearest-in-time
  // sampling rather than each carrying a copy of it.
  std::shared_ptr<const ULogCurveData> buildCombinedCurve(const QStringList& sources, Combine combine);
  // sources are [y, x] - the order atan2 is written in.
  std::shared_ptr<const ULogCurveData> buildAtan2Curve(const QStringList& sources, bool degrees);
  // Adds a derived curve to the tree under "computed", so it can be
  // dragged onto other plots like a logged one.
  void addComputedCurveItem(const QString& curveName);
  // Shared body of the Sum and Norm buttons: validate what is selected,
  // build the derived curve, and put it in the tree and on the plot.
  // `what` names the operation in the messages ("Sum", "Norm").
  void addFoldedCurveFromSelection(const QString& function, const QString& what, const QString& help);
  // Puts the derived curves back in the tree of a newly opened log,
  // recomputed from its data. Without this, a norm survives only where it
  // happens to sit on a plot, and disappears from the list it was added
  // to - so it cannot be dragged anywhere again.
  void restoreComputedCurves();

  // Samples three curves onto one timebase for the 3D view - the same
  // nearest-in-time matching the norm and the XY plot use.
  QVector<ULog3DPoint> buildXYZSeries(const QStringList& names);

  // One open 3D plot window. They are tracked so that opening another log
  // redraws them from it: a 3D window left showing the previous flight,
  // with no sign that it is stale, is worse than one that has emptied.
  struct Plot3DView
  {
    QPointer<ULog3DPlotWidget> view;
    QPointer<QWidget> window;
    QStringList names;  // the three curves, in X/Y/Z order
  };
  QVector<Plot3DView> _plot3DViews;
  void refresh3DViews();

  // Builds (and caches) the plot-space samples for one "topic/field"
  // curve. Returns null if the name doesn't resolve.
  std::shared_ptr<const ULogCurveData> curveData(const QString& curveName);

  QPushButton* _openButton;
  QLabel* _fileLabel;
  QPushButton* _exportCsvButton;
  QPushButton* _exportFolderButton;

  QLineEdit* _curveSearch;
  ULogCurveTree* _curveTree;
  // Sits in the plot toolbar; see showMissingCurveNotice().
  QLabel* _curveNoticeLabel = nullptr;
  // Parent row for derived curves; created on demand, dropped with the
  // rest of the tree when another log is opened.
  QTreeWidgetItem* _computedTopicItem = nullptr;
  // The derived curves themselves, remembered across log changes so they
  // can be rebuilt for the new one - see restoreComputedCurves().
  QStringList _computedCurves;
  ULogPlotTabs* _plotTabs;
  McapCameraPanel* _cameras;
  QCheckBox* _showVideo;
  QPushButton* _calibrationButton = nullptr;
  QCheckBox* _showHealth;
  VioHealthPanel* _health;
  // The whole plot pane - curve tree and plots - can be shown under the
  // replay instead of in the Plot tab. These remember where it belongs
  // and stand in while it is away.
  QWidget* _plotPane;
  QVBoxLayout* _plotHostLayout;
  QLabel* _plotMovedLabel;
  void setPlotsUnderReplay(bool underReplay);

  QTableWidget* _infoTable;

  // Hidden "Properties" tab: every PARAMETER logged in the file, plus an
  // export-to-text button. Kept out of the tab bar until the file-name
  // label has been clicked kPropertiesUnlockClicks times.
  static constexpr int kPropertiesUnlockClicks = 10;
  QTabWidget* _tabs;
  ContinuityPanel* _continuity;
  QWidget* _paramTab;
  QTableWidget* _paramTable;
  QLineEdit* _paramSearch;
  QLabel* _paramCountLabel;
  int _fileLabelClicks = 0;

  QLineEdit* _logSearch;
  QTableWidget* _logTable;

  ULogMapWidget* _map;
  QComboBox* _mapSourceCombo;
  QLabel* _trackInfoLabel;

  // Replay tab, and the flight state it plays back. The track is built
  // once per file and is also what the Trajectory map draws.
  ULogReplayPanel* _replayPanel;
  ULogReplayTrack _replayTrack;

  // Hidden "Analysis" tab, on the same idea as Properties above but
  // behind a password as well: kAnalysisUnlockClicks clicks in a row on
  // the "Replay" tab label, then the passphrase. Stays unlocked for the
  // session.
  static constexpr int kAnalysisUnlockClicks = 15;
  static constexpr qint64 kAnalysisClickGapMs = 5000;
  QWidget* _analysisTab;
  int _replayTabClicks = 0;
  qint64 _lastReplayTabClickMs = 0;
  bool _analysisUnlocked = false;

  // Hidden export of the decrypted plaintext ULog for an encrypted PX4 log:
  // kDecryptExportUnlockClicks consecutive clicks on the "sys_uuid" row in
  // the Info table, then the password.
  static constexpr int kDecryptExportUnlockClicks = 10;
  static constexpr qint64 kDecryptExportClickGapMs = 5000;
  int _sysUuidClicks = 0;
  qint64 _lastSysUuidClickMs = 0;

  // Automatic analysis: the report is built once per file and rendered as
  // HTML, which is also what gets printed to the PDF.
  QTextBrowser* _reportView;
  QPushButton* _exportReportButton;
  QPushButton* _exportWordButton;
  QLabel* _reportSummaryLabel;
  loganalysis::Report _report;

  // Selected by loadFile() from the file signature.
  std::unique_ptr<LogSource> _parser;
  // Format name, for the messages that have to name the
  // format ("Failed to parse ... file").
  QString _sourceFormat = "ULog";
  // Full path of the open log. The label only holds the file name, and
  // the CSV export needs the folder it came from and its base name.
  QString _loadedPath;
  // The vehicle_drone that has already been accepted, so a session that
  // opens several encrypted logs asks once.
  QByteArray _vehicleDrone;
  // Whether the file just opened was encrypted on disk.
  bool _fileWasEncrypted = false;
  std::vector<char> _fileBytes;

  // All topics share this origin so plots of different topics line up on
  // the common time axis.
  double _logStartUsec = 0.0;

  QHash<QString, std::shared_ptr<const ULogCurveData>> _curveCache;
};
