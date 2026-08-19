#pragma once

#include <QWidget>
#include <QTreeWidget>
#include <QHash>
#include <QJsonArray>

class QVBoxLayout;
#include <memory>
#include <vector>

#include "dataflash_parser.h"
#include "log_source.h"
#include "ulog_parser.h"
#include "ulog_replay_track.h"
#include "log_analysis.h"
#include "ulog_plot_widget.h"
#include "ulog_map_widget.h"

class QTableWidget;
class QLabel;
class QLineEdit;
class QPushButton;
class ULogPlotGrid;
class ULogPlotTabs;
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

// Standalone flight-log viewer, for both PX4 ULog (.ulg) and ArduPilot
// dataflash (.bin) files.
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

private slots:
  void onOpenFileClicked();
  void onLogSearchChanged(const QString& text);
  void onCurveSearchChanged(const QString& text);
  void onCurveActivated(QTreeWidgetItem* item, int column);
  void onSaveLayoutClicked();
  void onLoadLayoutClicked();
  void onMapSourceChanged(int index);
  void onParamSearchChanged(const QString& text);
  void onExportParamsClicked();
  void onExportReportClicked();
  void onExportWordClicked();

protected:
  // Counts clicks on the file-name label to reveal the hidden Properties
  // tab - see kPropertiesUnlockClicks.
  bool eventFilter(QObject* watched, QEvent* event) override;

private:
  void loadFile(const QString& path);
  void populateCurveTree();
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
  // The plot layout - tabs, tiling, curves, styles - as JSON. Used by the
  // Save/Load Layout buttons and to carry the layout across a file load,
  // since curve names are resolved against whatever log is open.
  QJsonArray captureLayout() const;
  void applyLayout(const QJsonArray& tabs, bool refit);
  void addCurvesToPlot(ULogPlotWidget* plot, const QStringList& curveNames);
  void addXYCurveToPlot(ULogPlotWidget* plot, const QStringList& curveNames);
  // Pairs two time series into one XY curve by matching each sample of the
  // Y signal to the nearest-in-time sample of the X signal.
  std::shared_ptr<const ULogCurveData> buildXYCurve(const QString& xName, const QString& yName);

  // Builds (and caches) the plot-space samples for one "topic/field"
  // curve. Returns null if the name doesn't resolve.
  std::shared_ptr<const ULogCurveData> curveData(const QString& curveName);

  QPushButton* _openButton;
  QLabel* _fileLabel;

  QLineEdit* _curveSearch;
  ULogCurveTree* _curveTree;
  ULogPlotTabs* _plotTabs;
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

  // Automatic analysis: the report is built once per file and rendered as
  // HTML, which is also what gets printed to the PDF.
  QTextBrowser* _reportView;
  QPushButton* _exportReportButton;
  QPushButton* _exportWordButton;
  QLabel* _reportSummaryLabel;
  loganalysis::Report _report;

  // Either a ULogParser (.ulg) or a DataflashParser (.bin), picked from
  // the file's magic bytes in loadFile().
  std::unique_ptr<LogSource> _parser;
  std::vector<char> _fileBytes;

  // All topics share this origin so plots of different topics line up on
  // the common time axis.
  double _logStartUsec = 0.0;

  QHash<QString, std::shared_ptr<const ULogCurveData>> _curveCache;
};
