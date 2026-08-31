#pragma once

#include <QString>

// Names for the coded values both firmwares log: flight modes, frame
// classes and error subsystems. Shared by the replay view and the log
// analysis so a mode is never spelled two different ways.

// PX4 vehicle_status.nav_state (NavigationState in vehicle_status.msg).
// Empty when the code is a free/unused slot.
QString px4NavStateName(int navState);

// ArduCopter MODE.Mode. Empty when the code is unknown.
QString ardupilotModeName(int mode);

// Whichever of the two applies, falling back to "Mode <n>".
QString flightModeName(int mode, bool dataflash);

// The mode a HEARTBEAT reports, which is neither of the above: the number
// in custom_mode is firmware-specific, so it can only be read once
// `autopilotType` (MAV_AUTOPILOT_*) says whose it is. `baseMode`
// (MAV_MODE_FLAG_*) is the fallback for an autopilot this does not know.
QString mavlinkFlightModeName(int autopilotType, unsigned customMode, unsigned baseMode);

// ArduPilot FRAME_CLASS.
QString frameClassName(int frameClass);

// ArduPilot ERR.Subsys.
QString errorSubsystemName(int subsystem);

// MAV_CMD carried by a mission item (PX4 navigator_mission_item.nav_cmd,
// ArduPilot CMD.CId). Falls back to "Command <n>" - the enum runs to
// thousands of values and only the ones that appear in a mission plan are
// worth spelling out.
QString missionCommandName(int command);
