#pragma once

#include <QString>

class QSerialPortInfo;

// USB vendor/product ID -> board type lookup, ported from QGroundControl's
// Comms/QGCSerialPortInfo.cc + USBBoardInfo.json (Pixhawk/SiK Radio entries
// only; RTK GPS/OpenPilot entries are dropped since this tool can't flash
// them). Used by FirmwareUpgradeWorker to auto-detect a flashable board
// among the currently available serial ports.
namespace FirmwareBoardInfo
{
enum class BoardType
{
  Pixhawk,
  SiKRadio,
  Unknown
};

// Looks up vendorIdentifier()/productIdentifier() from `info` in the known
// board table. Returns false (boardType left Unknown) if not recognized.
bool getBoardInfo(const QSerialPortInfo& info, BoardType& boardType, QString& name);

// true: this port is a board type we know how to flash (Pixhawk or SiK Radio).
bool canFlash(const QSerialPortInfo& info);
}  // namespace FirmwareBoardInfo
