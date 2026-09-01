#pragma once

#include <QString>
#include <QVector>

#include "mission_manager.h"

// Reading and writing QGroundControl .plan files, so a plan made here
// opens in QGC and one made there opens here.
//
// The format is QGC's version 2 mission JSON (MissionController::save /
// _loadJsonMissionFileV2): a top-level object with "fileType": "Plan" and
// a "mission" object holding the planned home position and an array of
// items. Each simple item is
//
//   { "type": "SimpleItem", "command": 16, "frame": 3,
//     "params": [hold, accept, pass, yaw, lat, lon, alt],
//     "autoContinue": true, "doJumpId": 1, "Altitude": 50,
//     "AltitudeMode": 1 }
//
// where params is MAV_CMD's seven parameters in order - which is exactly
// what a MISSION_ITEM_INT carries, so the conversion is mechanical.
//
// Complex items (survey grids, corridor scans) are QGC's own construct
// rather than anything the wire understands. They are refused by name
// instead of being silently dropped, since a survey read as an empty plan
// is worse than one that would not open.
namespace missionplan
{

struct Plan
{
  QVector<MissionItem> items;
  // Where the plan says home is. QGC always writes one; it is what
  // relative altitudes in the file are measured from.
  double homeLatitude = 0.0;
  double homeLongitude = 0.0;
  double homeAltitude = 0.0;
  bool hasHome = false;
};

// Empty `error` on success.
bool save(const Plan& plan, const QString& path, QString* error);
bool load(const QString& path, Plan* plan, QString* error);

}  // namespace missionplan
