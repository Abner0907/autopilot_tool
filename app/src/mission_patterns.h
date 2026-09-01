#pragma once

#include <QString>
#include <QVector>

#include "mission_manager.h"

// Survey and structure-scan patterns: an area drawn on the map turned into
// the waypoints that cover it, after QGroundControl's SurveyComplexItem
// and StructureScanComplexItem (the two PlanCreators the user asked for
// are only the buttons that make those items).
//
// QGC keeps a pattern alive as a "complex item" that re-generates its
// transects whenever a parameter changes, and only expands it to mission
// items on upload. Here a pattern is expanded once, into ordinary
// waypoints in the plan: they can then be edited, moved and saved like any
// other, but changing the area afterwards means generating it again.
// That is the trade for a plan format that stays plain SimpleItems.
namespace missionpattern
{

struct GeoPoint
{
  double lat = 0.0;
  double lon = 0.0;
};

struct SurveyParams
{
  double altitude = 30.0;      // metres above home
  double lineSpacing = 25.0;   // metres between transects
  double gridAngleDeg = 0.0;   // 0 = transects run west-east
  double turnaroundDistance = 0.0;  // extra run past the area at each end
  double holdSeconds = 0.0;
};

// Boustrophedon lines across `polygon`, clipped to it. Empty with `error`
// set when the area or the spacing cannot produce any.
QVector<MissionItem> survey(const QVector<GeoPoint>& polygon, const SurveyParams& params, QString* error);

struct StructureScanParams
{
  double scanDistance = 15.0;   // how far outside the structure to fly
  double bottomAltitude = 10.0; // lowest layer, metres above home
  double layerHeight = 10.0;    // vertical step between layers
  int layers = 3;
  bool startFromTop = false;
  // Face the structure at every waypoint, which is what makes the
  // photographs of it usable.
  bool pointAtStructure = true;
};

// Loops around `polygon`, offset outwards and stacked in layers.
QVector<MissionItem> structureScan(const QVector<GeoPoint>& polygon, const StructureScanParams& params,
                                   QString* error);

}  // namespace missionpattern
