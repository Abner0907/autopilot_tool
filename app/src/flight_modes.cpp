#include "flight_modes.h"

QString px4NavStateName(int navState)
{
  switch (navState)
  {
    case 0: return "Manual";
    case 1: return "Altitude";
    case 2: return "Position";
    case 3: return "Mission";
    case 4: return "Loiter";
    case 5: return "RTL";
    case 8: return "Land (engine fail)";
    case 9: return "Land (GPS fail)";
    case 10: return "Acro";
    case 12: return "Descend";
    case 13: return "Termination";
    case 14: return "Offboard";
    case 15: return "Stabilized";
    case 17: return "Takeoff";
    case 18: return "Land";
    case 19: return "Follow target";
    case 20: return "Precision land";
    case 21: return "Orbit";
    case 22: return "Sport";
    case 23: return "Gradual";
    default: return QString();
  }
}

QString ardupilotModeName(int mode)
{
  switch (mode)
  {
    case 0: return "Stabilize";
    case 1: return "Acro";
    case 2: return "AltHold";
    case 3: return "Auto";
    case 4: return "Guided";
    case 5: return "Loiter";
    case 6: return "RTL";
    case 7: return "Circle";
    case 9: return "Land";
    case 11: return "Drift";
    case 13: return "Sport";
    case 14: return "Flip";
    case 15: return "AutoTune";
    case 16: return "PosHold";
    case 17: return "Brake";
    case 18: return "Throw";
    case 19: return "Avoid_ADSB";
    case 20: return "Guided_NoGPS";
    case 21: return "Smart_RTL";
    case 22: return "FlowHold";
    case 23: return "Follow";
    case 24: return "ZigZag";
    case 25: return "SystemID";
    case 26: return "Heli_Autorotate";
    case 27: return "Auto RTL";
    case 28: return "Turtle";
    default: return QString();
  }
}

QString flightModeName(int mode, bool dataflash)
{
  const QString name = dataflash ? ardupilotModeName(mode) : px4NavStateName(mode);
  return name.isEmpty() ? QString("Mode %1").arg(mode) : name;
}

QString mavlinkFlightModeName(int autopilotType, unsigned customMode, unsigned baseMode)
{
  // MAV_AUTOPILOT_ARDUPILOTMEGA. ArduPilot puts the mode number straight
  // into custom_mode, so it is the same value MODE.Mode carries in a
  // dataflash log.
  if (autopilotType == 3)
  {
    const QString name = ardupilotModeName(static_cast<int>(customMode));
    return name.isEmpty() ? QString("Mode %1").arg(customMode) : name;
  }

  // MAV_AUTOPILOT_PX4. PX4 packs its mode into the upper two bytes:
  // main mode in bits 16-23, sub mode in bits 24-31 (px4_custom_mode.h).
  // That is a different enumeration from vehicle_status.nav_state, which
  // is why this cannot go through px4NavStateName().
  if (autopilotType == 12)
  {
    const unsigned mainMode = (customMode >> 16) & 0xFF;
    const unsigned subMode = (customMode >> 24) & 0xFF;
    switch (mainMode)
    {
      case 1: return "Manual";
      case 2: return "Altitude";
      case 3: return "Position";
      case 4:
        switch (subMode)
        {
          case 1: return "Auto: ready";
          case 2: return "Takeoff";
          case 3: return "Loiter";
          case 4: return "Mission";
          case 5: return "RTL";
          case 6: return "Land";
          case 7: return "RTGS";
          case 8: return "Follow target";
          case 9: return "Precision land";
          case 10: return "VTOL takeoff";
          default: return "Auto";
        }
      case 5: return "Acro";
      case 6: return "Offboard";
      case 7: return "Stabilized";
      case 8: return "Rattitude";
      case 9: return "Simple";
      case 10: return "Terrain follow";
      default: break;
    }
    return QString("Mode %1.%2").arg(mainMode).arg(subMode);
  }

  // Some other (or unidentified) autopilot. MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
  // says the number means something firmware-specific that cannot be named
  // from here; without it there is nothing but the base-mode flags.
  if (baseMode & 0x01)  // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
  {
    return QString("Mode %1").arg(customMode);
  }
  if (baseMode & 0x04)  // MAV_MODE_FLAG_AUTO_ENABLED
  {
    return "Auto";
  }
  if (baseMode & 0x08)  // MAV_MODE_FLAG_GUIDED_ENABLED
  {
    return "Guided";
  }
  if (baseMode & 0x10)  // MAV_MODE_FLAG_STABILIZE_ENABLED
  {
    return "Stabilized";
  }
  if (baseMode & 0x40)  // MAV_MODE_FLAG_MANUAL_INPUT_ENABLED
  {
    return "Manual";
  }
  return QString("Mode %1").arg(customMode);
}

QString frameClassName(int frameClass)
{
  switch (frameClass)
  {
    case 0: return "Undefined";
    case 1: return "Quad";
    case 2: return "Hexa";
    case 3: return "Octa";
    case 4: return "OctaQuad";
    case 5: return "Y6";
    case 6: return "Heli";
    case 7: return "Tri";
    case 8: return "SingleCopter";
    case 9: return "CoaxCopter";
    case 10: return "BiCopter";
    case 11: return "Heli_Dual";
    case 12: return "DodecaHexa";
    case 13: return "HeliQuad";
    case 14: return "Deca";
    case 15: return "Scripting Matrix";
    case 16: return "6DoF Scripting";
    case 17: return "Dynamic Scripting Matrix";
    default: return QString("Frame class %1").arg(frameClass);
  }
}

QString errorSubsystemName(int subsystem)
{
  switch (subsystem)
  {
    case 1: return "Main";
    case 2: return "Radio";
    case 3: return "Compass";
    case 4: return "Optical flow";
    case 5: return "Throttle failsafe";
    case 6: return "Battery failsafe";
    case 7: return "GPS failsafe";
    case 8: return "GCS failsafe";
    case 9: return "Fence";
    case 10: return "Flight mode";
    case 11: return "GPS glitch";
    case 12: return "Crash check";
    case 13: return "Flip";
    case 14: return "Autotune";
    case 15: return "Parachute";
    case 16: return "EKF check";
    case 17: return "EKF failsafe";
    case 18: return "Barometer";
    case 19: return "CPU failsafe";
    case 20: return "ADSB";
    case 21: return "Terrain";
    case 22: return "Navigation";
    case 23: return "Terrain failsafe";
    case 24: return "EKF primary changed";
    case 25: return "Thrust loss check";
    case 26: return "Sensor failsafe";
    case 27: return "Deadreckon failsafe";
    default: return QString("Subsystem %1").arg(subsystem);
  }
}

QString missionCommandName(int command)
{
  switch (command)
  {
    case 16: return "Waypoint";
    case 17: return "Loiter (unlimited)";
    case 18: return "Loiter (turns)";
    case 19: return "Loiter (time)";
    case 20: return "Return to launch";
    case 21: return "Land";
    case 22: return "Takeoff";
    case 30: return "Continue and change altitude";
    case 31: return "Loiter to altitude";
    case 82: return "Spline waypoint";
    case 84: return "VTOL takeoff";
    case 85: return "VTOL land";
    case 92: return "Delay";
    case 93: return "Wait for altitude";
    case 112: return "Condition: delay";
    case 113: return "Condition: change altitude";
    case 114: return "Condition: distance";
    case 115: return "Condition: yaw";
    case 176: return "Set mode";
    case 177: return "Jump";
    case 178: return "Change speed";
    case 179: return "Set home";
    case 181: return "Set relay";
    case 183: return "Set servo";
    case 184: return "Repeat servo";
    case 189: return "Land start";
    case 195: return "Set ROI (location)";
    case 196: return "Set ROI (waypoint offset)";
    case 197: return "Set ROI (none)";
    case 201: return "Set ROI";
    case 203: return "Camera: trigger";
    case 205: return "Mount control";
    case 206: return "Camera: trigger distance";
    case 208: return "Parachute";
    case 400: return "Arm / disarm";
    case 530: return "Camera: set mode";
    case 2000: return "Image: start capture";
    case 2001: return "Image: stop capture";
    case 2500: return "Video: start capture";
    case 2501: return "Video: stop capture";
    default: return QString("Command %1").arg(command);
  }
}
