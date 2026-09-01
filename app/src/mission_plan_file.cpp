#include "mission_plan_file.h"

#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <cmath>

namespace missionplan
{
namespace
{
// QGC writes 1 at the top level and 2 inside "mission"; anything else is
// an older file it would itself convert on load.
constexpr int kPlanFileVersion = 1;
constexpr int kMissionVersion = 2;

// QGC's AltitudeMode enum: 1 is "relative to home", which is what this
// app plans in.
constexpr int kAltitudeModeRelative = 1;
constexpr int kAltitudeModeAbsolute = 2;
constexpr int kAltitudeModeTerrain = 3;

int altitudeModeForFrame(quint8 frame)
{
  switch (frame)
  {
    case MAV_FRAME_GLOBAL:
    case MAV_FRAME_GLOBAL_INT:
      return kAltitudeModeAbsolute;
    case MAV_FRAME_GLOBAL_TERRAIN_ALT:
    case MAV_FRAME_GLOBAL_TERRAIN_ALT_INT:
      return kAltitudeModeTerrain;
    default:
      return kAltitudeModeRelative;
  }
}
}  // namespace

bool save(const Plan& plan, const QString& path, QString* error)
{
  QJsonArray items;
  for (int i = 0; i < plan.items.size(); ++i)
  {
    const MissionItem& item = plan.items[i];

    // MAV_CMD's seven parameters, in order - params 5/6/7 are latitude,
    // longitude and altitude for a navigation command.
    QJsonArray params;
    params.append(item.param1);
    params.append(item.param2);
    params.append(item.param3);
    // NaN is what "leave the yaw alone" means, and JSON has no NaN: QGC
    // writes null there and reads it back the same way.
    if (std::isnan(item.param4))
    {
      params.append(QJsonValue::Null);
    }
    else
    {
      params.append(item.param4);
    }
    params.append(item.latitude);
    params.append(item.longitude);
    params.append(item.altitude);

    QJsonObject json;
    json["type"] = "SimpleItem";
    json["command"] = static_cast<int>(item.command);
    json["frame"] = static_cast<int>(item.frame);
    json["params"] = params;
    json["autoContinue"] = item.autoContinue;
    json["doJumpId"] = i + 1;
    json["Altitude"] = item.altitude;
    json["AltitudeMode"] = altitudeModeForFrame(item.frame);
    json["AMSLAltAboveTerrain"] = QJsonValue::Null;
    items.append(json);
  }

  QJsonArray home;
  home.append(plan.homeLatitude);
  home.append(plan.homeLongitude);
  home.append(plan.homeAltitude);

  QJsonObject mission;
  mission["version"] = kMissionVersion;
  mission["items"] = items;
  mission["plannedHomePosition"] = home;
  // PX4 quadrotor, which is what this app is normally pointed at. QGC
  // reads these to pick sensible defaults when the plan is opened with no
  // vehicle connected.
  mission["firmwareType"] = static_cast<int>(MAV_AUTOPILOT_PX4);
  mission["vehicleType"] = static_cast<int>(MAV_TYPE_QUADROTOR);
  mission["cruiseSpeed"] = 15.0;
  mission["hoverSpeed"] = 5.0;
  mission["globalPlanAltitudeMode"] = kAltitudeModeRelative;

  QJsonObject root;
  root["fileType"] = "Plan";
  root["version"] = kPlanFileVersion;
  root["groundStation"] = "Autopilot Tools";
  root["mission"] = mission;
  // QGC expects these two sections to exist even when they are empty.
  QJsonObject geoFence;
  geoFence["version"] = 2;
  geoFence["circles"] = QJsonArray();
  geoFence["polygons"] = QJsonArray();
  root["geoFence"] = geoFence;
  QJsonObject rally;
  rally["version"] = 2;
  rally["points"] = QJsonArray();
  root["rallyPoints"] = rally;

  QFile file(path);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate))
  {
    if (error)
    {
      *error = QString("Could not write %1: %2").arg(path, file.errorString());
    }
    return false;
  }
  file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
  if (error)
  {
    error->clear();
  }
  return true;
}

bool load(const QString& path, Plan* plan, QString* error)
{
  const auto fail = [error](const QString& message) {
    if (error)
    {
      *error = message;
    }
    return false;
  };

  QFile file(path);
  if (!file.open(QIODevice::ReadOnly))
  {
    return fail(QString("Could not read %1: %2").arg(path, file.errorString()));
  }

  QJsonParseError parseError{};
  const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &parseError);
  if (parseError.error != QJsonParseError::NoError || !doc.isObject())
  {
    return fail(QString("Not a valid .plan file: %1").arg(parseError.errorString()));
  }

  const QJsonObject root = doc.object();
  if (root["fileType"].toString() != "Plan")
  {
    return fail("That file is not a plan (its fileType is not \"Plan\").");
  }
  const QJsonObject mission = root["mission"].toObject();
  if (mission.isEmpty())
  {
    return fail("The plan has no mission in it.");
  }

  Plan loaded;
  const QJsonArray home = mission["plannedHomePosition"].toArray();
  if (home.size() >= 3)
  {
    loaded.homeLatitude = home[0].toDouble();
    loaded.homeLongitude = home[1].toDouble();
    loaded.homeAltitude = home[2].toDouble();
    loaded.hasHome = true;
  }

  for (const QJsonValue& value : mission["items"].toArray())
  {
    const QJsonObject json = value.toObject();
    const QString type = json["type"].toString();
    if (type != "SimpleItem")
    {
      // Survey grids and the like are built by QGC out of many items and
      // cannot be represented here without reimplementing that geometry.
      return fail(QString("This plan contains a \"%1\" item (a survey or pattern), which this app cannot edit.\n\n"
                          "Open it in QGroundControl, or remove the pattern there and save again.")
                      .arg(type.isEmpty() ? QString("complex") : type));
    }

    const QJsonArray params = json["params"].toArray();
    if (params.size() < 7)
    {
      return fail("A mission item in that plan has fewer than seven parameters.");
    }

    MissionItem item;
    item.command = static_cast<quint16>(json["command"].toInt(MAV_CMD_NAV_WAYPOINT));
    item.frame = static_cast<quint8>(json["frame"].toInt(MAV_FRAME_GLOBAL_RELATIVE_ALT_INT));
    item.param1 = static_cast<float>(params[0].toDouble());
    item.param2 = static_cast<float>(params[1].toDouble());
    item.param3 = static_cast<float>(params[2].toDouble());
    // null means "no yaw preference", which is NaN on the wire.
    item.param4 = params[3].isNull() ? NAN : static_cast<float>(params[3].toDouble());
    item.latitude = params[4].toDouble();
    item.longitude = params[5].toDouble();
    item.altitude = params[6].toDouble();
    item.autoContinue = json["autoContinue"].toBool(true);
    loaded.items.append(item);
  }

  *plan = loaded;
  if (error)
  {
    error->clear();
  }
  return true;
}

}  // namespace missionplan
