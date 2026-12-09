#pragma once

#include <QWidget>
#include <QTableWidget>
#include <QMap>
#include <QVector>

#include <QElapsedTimer>
#include <QPointer>

#include "mavlink_inspector.h"
#include "plot_widget.h"
#include "ulog_plot3d_widget.h"

class QListWidget;
class QListWidgetItem;
class QTableWidgetItem;
class QMimeData;

// Field table that hands out the drag payload the plots accept. Overriding
// mimeData() is the only reason for the subclass, so it needs no Q_OBJECT.
class InspectorFieldTable : public QTableWidget
{
public:
  explicit InspectorFieldTable(int rows, int columns, QWidget* parent = nullptr);

protected:
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
  QMimeData* mimeData(const QList<QTableWidgetItem*>& items) const override;
#else
  QMimeData* mimeData(const QList<QTableWidgetItem*> items) const override;
#endif
};
class QLabel;
class QComboBox;
class QVBoxLayout;
class QPushButton;

// MAVLink message inspector: browse every message type seen so far with
// its live update rate, inspect a selected message's fields, and plot any
// numeric field over time. Modeled on
// MAVLinkInspectorController/MAVLinkChartController/QGCMAVLinkMessage in
// FlyDynamics3/QGC, and PlotJuggler's live-timeseries plotting concept -
// but self-contained (no QtCharts/PlotJuggler dependency).
//
// The right side holds one or more independent plot panels (stacked rows,
// "+ Add Plot" to create more) rather than a single fixed plot, so
// different fields can be grouped by unit/scale onto separate plots -
// each field row's "Plot" combo picks which one a checked field goes to.
class InspectorWindow : public QWidget
{
  Q_OBJECT
public:
  explicit InspectorWindow(MavlinkInspector* inspector, QWidget* parent = nullptr);

private slots:
  void refreshMessageList();
  void refreshRatesDisplay();
  void onMessageSelectionChanged();
  void refreshFieldTable();
  void sampleCheckedFields();
  void addPlot();
  // Opens the three selected numeric fields as one live 3D plot.
  void openPlot3D();
  void toggleTlogRecording();
  void updateRecordingUi();

private:
  struct PlottedField
  {
    quint32 msgid;
    QString fieldName;
    int plotIndex;
  };

  QString selectedLabel() const;
  QString seriesDisplayName(quint32 msgid, const QString& fieldName) const;
  void removePlot(int plotIndex);
  // Handles fields dropped onto a plot: each payload entry is
  // "<msgid>\t<fieldName>".
  void onCurvesDropped(int plotIndex, const QStringList& payload);
  void onCurveRemoved(int plotIndex, const QString& seriesName);

  MavlinkInspector* _inspector;

  QPushButton* _recordTlogButton;
  QLabel* _recordStatusLabel;
  bool _hasCompletedRecording = false;
  QString _lastRecordedFilePath;
  quint64 _lastRecordedMessages = 0;
  quint64 _lastRecordedBytes = 0;

  QListWidget* _messageList;
  InspectorFieldTable* _fieldTable;
  QLabel* _rateLabel;

  QVBoxLayout* _plotsColumn;
  QVector<PlotWidget*> _plots;
  QVector<QWidget*> _plotContainers;

  // Every field currently being sampled into a plot. A field can be
  // dropped onto several plots at once, so this is a flat list rather than
  // a name->plot map (which is what the removed "Target Plot" combo
  // implied - one destination per field).
  QVector<PlottedField> _plottedFields;

  // One open 3D plot window, fed live from the same sample tick as the 2D
  // plots. All three fields come from one message - the field table only
  // ever shows one at a time.
  struct Plot3DView
  {
    QPointer<ULog3DPlotWidget> view;
    QPointer<QWidget> window;
    quint32 msgid = 0;
    QStringList fields;  // X, Y, Z
    QElapsedTimer clock;
  };
  QVector<Plot3DView> _plot3DViews;
  void sample3DViews();

  // msgid the field table was last populated for. Row count alone isn't a
  // reliable signal that the table needs rebuilding (two different
  // messages can happen to have the same field count), so track this
  // explicitly and force a full rebuild whenever it changes.
  quint32 _fieldTableMsgid = 0;
  bool _hasFieldTableMsgid = false;
};
