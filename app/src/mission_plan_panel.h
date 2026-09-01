#pragma once

#include <QVector>
#include <QWidget>

#include "mission_manager.h"
#include "mission_plan_file.h"
#include "mission_patterns.h"

class QLabel;
class QPushButton;
class QTableWidget;
class QDoubleSpinBox;

// Mission planning, laid out the way QGroundControl's PlanView is: a list
// of items that can be edited in place, buttons to insert the command
// types a flight is built from, file open/save in QGC's own .plan format,
// and the upload/download/clear that move the plan to and from the
// vehicle. The map is the other half of it - clicks add items and markers
// can be dragged - which the host window wires up.
//
// The plan is a plain QVector<MissionItem>, i.e. exactly what goes on the
// wire. QGC keeps a layer of visual items on top of that so a survey grid
// can expand into many mission items; nothing here does that, so the two
// are the same list.
class MissionPlanPanel : public QWidget
{
  Q_OBJECT
public:
  MissionPlanPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

  const QVector<MissionItem>& mission() const { return _mission; }

  // Appends a waypoint (or whatever type is selected for insertion) at a
  // position clicked on the map.
  void addItemAt(double latitude, double longitude);
  // The area drawn on the map, which the survey and structure-scan
  // patterns are generated over.
  void setArea(const QVector<missionpattern::GeoPoint>& area);

  // Moves an existing item, for a marker dragged on the map.
  void moveItem(int index, double latitude, double longitude);
  // Row the user is working on, so the map can highlight it.
  int currentIndex() const;

signals:
  // The patterns need an area; this asks the window to turn the map's
  // area tool on so one can be drawn.
  void areaRequested();

  // The plan changed and the map should be redrawn from mission().
  void missionChanged();
  // Progress and errors, for the window's status line.
  void statusMessage(const QString& message, bool isError);
  // A row was selected, so the map can show which item that is.
  void currentIndexChanged(int index);

private slots:
  void onCellChanged(int row, int column);
  void onSelectionChanged();
  void onInsertWaypoint();
  void onInsertTakeoff();
  void onInsertLand();
  void onInsertReturn();
  void onSurvey();
  void onStructureScan();
  void onDeleteItem();
  void onMoveUp();
  void onMoveDown();
  void onNewPlan();
  void onOpenPlan();
  void onSavePlan();
  void onUpload();
  void onDownload();
  void onClearVehicle();
  void onDownloaded(const QVector<MissionItem>& items);

private:
  // Inserts after the selected row - QGC's "insert here" behaviour, which
  // is what makes building a plan in the middle of one possible.
  void insertItem(const MissionItem& item);
  void rebuildTable();
  void updateStatistics();
  void updateEnabledState();
  // Distance along the planned route, in metres.
  double routeDistance() const;
  // A sensible position for an item inserted from a button rather than
  // from a map click: after the last one, else home, else the vehicle.
  bool defaultPosition(double* latitude, double* longitude) const;

  MavlinkReceiver* _receiver;
  MissionManager* _manager;
  QVector<MissionItem> _mission;
  // Set while the table is being rebuilt, so the cellChanged() that comes
  // from filling a cell is not read back as an edit.
  bool _rebuilding = false;

  QTableWidget* _table;
  QDoubleSpinBox* _defaultAltitudeSpin;
  QLabel* _statisticsLabel;

  QPushButton* _insertWaypointButton;
  QPushButton* _insertTakeoffButton;
  QPushButton* _insertLandButton;
  QPushButton* _insertReturnButton;
  QPushButton* _surveyButton;
  QPushButton* _structureScanButton;
  // Corners of the area drawn on the map, in WGS-84.
  QVector<missionpattern::GeoPoint> _area;
  QPushButton* _deleteButton;
  QPushButton* _upButton;
  QPushButton* _downButton;

  QPushButton* _uploadButton;
  QPushButton* _downloadButton;
  QPushButton* _clearVehicleButton;

  // Where the plan was last opened from or saved to, so Save does not ask
  // again for the same file.
  QString _planPath;
};
