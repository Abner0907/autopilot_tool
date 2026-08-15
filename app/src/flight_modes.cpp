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
