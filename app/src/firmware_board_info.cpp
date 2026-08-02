#include "firmware_board_info.h"

#include <QSerialPortInfo>

namespace FirmwareBoardInfo
{
namespace
{
struct BoardEntry
{
  quint16 vendorId;
  quint16 productId;  // 0 means "match any product ID for this vendor"
  BoardType boardType;
  const char* name;
};

// Ported from QGroundControl's Comms/USBBoardInfo.json "boardInfo" array
// (Pixhawk + SiK Radio entries only).
const BoardEntry kBoardTable[] = {
    {9900, 16, BoardType::Pixhawk, "PX4 FMU V1"},
    {9900, 17, BoardType::Pixhawk, "PX4 FMU V2"},
    {9900, 18, BoardType::Pixhawk, "PX4 FMU V4"},
    {9900, 19, BoardType::Pixhawk, "PX4 FMU V4 PRO"},
    {9900, 22, BoardType::Pixhawk, "PX4 FMU V2 (bootloader)"},
    {9900, 4097, BoardType::Pixhawk, "AeroCore"},
    {9900, 33, BoardType::Pixhawk, "AUAV X2.1 FMU V2"},
    {9900, 48, BoardType::Pixhawk, "MindPX FMU V2"},
    {9900, 50, BoardType::Pixhawk, "PX4 FMU V5"},
    {12677, 51, BoardType::Pixhawk, "PX4 FMU V5X"},
    {7052, 54, BoardType::Pixhawk, "PX4 FMU V6U"},
    {12677, 53, BoardType::Pixhawk, "PX4 FMU V6X"},
    {12677, 56, BoardType::Pixhawk, "PX4 FMU V6C"},
    {13891, 29, BoardType::Pixhawk, "PX4 FMU V6X-RT"},
    {9900, 64, BoardType::Pixhawk, "TAP V1"},
    {9900, 65, BoardType::Pixhawk, "ASC V1"},
    {9900, 1, BoardType::Pixhawk, "Omnibus F4 SD"},
    {8137, 28, BoardType::Pixhawk, "PX4 FMUK66 v3.x"},
    {8137, 36, BoardType::Pixhawk, "Tropic-Community VMU"},
    {1155, 41775, BoardType::Pixhawk, "PX4 FMU ModalAI FCv1"},
    {1155, 41776, BoardType::Pixhawk, "PX4 FMU ModalAI FCv2"},
    {12642, 75, BoardType::Pixhawk, "PX4 DurandalV1"},
    {12642, 80, BoardType::Pixhawk, "Holybro Kakute Flight Controller"},
    {4104, 1, BoardType::Pixhawk, "PX4 FMU UVify Core"},
    {12643, 76, BoardType::Pixhawk, "CUAV Flight Controller"},
    {1155, 55, BoardType::Pixhawk, "PX4 FMU SmartAP AIRLink"},
    {12677, 57, BoardType::Pixhawk, "ARK FMU V6X"},
    {12677, 58, BoardType::Pixhawk, "ARK Pi6X"},
    {12677, 59, BoardType::Pixhawk, "ARK FPV"},
    {1155, 22336, BoardType::Pixhawk, "ArduPilot ChibiOS"},
    {4617, 22336, BoardType::Pixhawk, "ArduPilot ChibiOS"},
    {4617, 22337, BoardType::Pixhawk, "ArduPilot ChibiOS"},
    {12642, 0, BoardType::Pixhawk, "Holybro"},
    {11694, 0, BoardType::Pixhawk, "CubePilot"},
    {2702, 110, BoardType::Pixhawk, "JFB JFB110"},
    {13735, 1, BoardType::Pixhawk, "ThePeach FCC-K1"},
    {13735, 2, BoardType::Pixhawk, "ThePeach FCC-R1"},
    {9900, 4119, BoardType::Pixhawk, "mRo Pixracer Pro"},
    {9900, 4130, BoardType::Pixhawk, "mRo Control Zero Classic"},
    {9900, 4131, BoardType::Pixhawk, "mRo Control Zero H7"},
    {9900, 4132, BoardType::Pixhawk, "mRo Control Zero H7 OEM"},
    {9900, 4388, BoardType::Pixhawk, "3DR Control Zero H7 OEM Rev G"},
    {13891, 5600, BoardType::Pixhawk, "ZeroOne X6"},

    {1027, 24597, BoardType::SiKRadio, "SiK Radio (3DR)"},
    {4292, 60000, BoardType::SiKRadio, "SiK Radio (SILabs)"},
    {12346, 4097, BoardType::SiKRadio, "DroneBridge Radio"},
};

}  // namespace

bool getBoardInfo(const QSerialPortInfo& info, BoardType& boardType, QString& name)
{
  boardType = BoardType::Unknown;

  if (info.isNull())
  {
    return false;
  }

  for (const BoardEntry& entry : kBoardTable)
  {
    if (info.vendorIdentifier() == entry.vendorId &&
        (info.productIdentifier() == entry.productId || entry.productId == 0))
    {
      boardType = entry.boardType;
      name = QString::fromLatin1(entry.name);
      return true;
    }
  }

  return false;
}

bool canFlash(const QSerialPortInfo& info)
{
  BoardType boardType;
  QString name;
  if (!getBoardInfo(info, boardType, name))
  {
    return false;
  }
  return boardType == BoardType::Pixhawk || boardType == BoardType::SiKRadio;
}

}  // namespace FirmwareBoardInfo
