#pragma once

#include <QWidget>
#include <QMap>
#include <QVector>

#include "mavlink_inspector.h"
#include "plot_widget.h"

class QListWidget;
class QListWidgetItem;
class QTableWidget;
class QTableWidgetItem;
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
  void refreshPlotCombos();

  MavlinkInspector* _inspector;

  QListWidget* _messageList;
  QTableWidget* _fieldTable;
  QLabel* _rateLabel;

  QVBoxLayout* _plotsColumn;
  QVector<PlotWidget*> _plots;
  QVector<QWidget*> _plotContainers;

  // key: "msgid|fieldname" -> which plot it's currently routed to.
  QMap<QString, PlottedField> _plottedFields;

  // msgid the field table was last populated for. Row count alone isn't a
  // reliable signal that the table needs rebuilding (two different
  // messages can happen to have the same field count), which previously
  // let a row's combo box/connection survive a message switch still bound
  // to the old message's field - so track this explicitly and force a
  // full rebuild whenever it changes.
  quint32 _fieldTableMsgid = 0;
  bool _hasFieldTableMsgid = false;
};
