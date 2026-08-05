#pragma once

#include <QObject>
#include <QSerialPort>
#include <QString>

class FirmwareImage;

// PX4/SiK bootloader wire protocol, ported from QGroundControl's
// Vehicle/VehicleSetup/Bootloader.cc/h. Talks to a board that is already
// sitting in its bootloader (or, for a SiK radio, can be dropped into
// bootloader/command mode over AT commands) and drives it through the
// erase/program/verify/reboot sequence.
//
// Blocking by design (uses QSerialPort::waitForReadyRead loops) - callers
// must run this on a worker thread, not the GUI thread. See
// firmware_upgrade_worker.h.
class Bootloader : public QObject
{
  Q_OBJECT
public:
  explicit Bootloader(bool sikRadio, QObject* parent = nullptr);

  QString errorString() const { return _errorString; }

  bool open(const QString& portName);

  // Kicks a *running* flight stack on `portName` into its bootloader, the
  // way px_uploader.py's uploader.send_reboot() does: open the port at a
  // flight stack baud rate, spam the MAVLINK reboot-to-bootloader packets
  // and then the NSH "reboot -b"/"reboot" console commands, and close
  // again so the board can re-enumerate as a bootloader device. There is
  // no reply to wait for - the caller re-scans the serial ports afterwards
  // to find the bootloader. Returns false only if the port couldn't be
  // opened/written at all (errorString is set in that case).
  static bool sendRebootToBootloader(const QString& portName, qint32 flightStackBaud, QString& errorString);
  void close() { _port.close(); }
  bool getBoardInfo(quint32& bootloaderVersion, quint32& boardId, quint32& flashSize);
  bool initFlashSequence();
  bool erase();
  bool program(const FirmwareImage* image);
  bool verify(const FirmwareImage* image);
  bool reboot();

  // Simulated board id for boards which report a larger flash size than
  // their real board id would suggest (see getBoardInfo()).
  static const int boardIdPX4FMUV2 = 9;
  static const int boardIdPX4FMUV3 = 255;

signals:
  void updateProgress(int curr, int total);

private:
  bool _sync();
  bool _syncWorker();
  bool _binProgram(const FirmwareImage* image);
  bool _ihxProgram(const FirmwareImage* image);
  bool _write(const quint8* data, qint64 maxSize);
  bool _write(quint8 byte);
  bool _write(const char* data);
  bool _read(quint8* data, qint64 bytesExpected, int readTimeoutMs = kReadTimeoutMs);
  bool _sendCommand(quint8 cmd, int responseTimeoutMs = kResponseTimeoutMs);
  bool _getCommandResponse(int responseTimeoutMs = kResponseTimeoutMs);
  bool _protoGetDevice(quint8 param, quint32& value);
  bool _verifyBytes(const FirmwareImage* image);
  bool _binVerifyBytes(const FirmwareImage* image);
  bool _ihxVerifyBytes(const FirmwareImage* image);
  bool _verifyCrc();
  QString _getNextLine(int timeoutMs);
  bool _get3drRadioBoardId(quint32& boardId);

  enum
  {
    // Protocol bytes
    kProtoInSync = 0x12,
    kProtoBadSiliconRev = 0x14,
    kProtoEoc = 0x20,

    // Reply bytes
    kProtoOk = 0x10,
    kProtoFailed = 0x11,
    kProtoInvalid = 0x13,

    // Command bytes
    kProtoGetSync = 0x21,
    kProtoGetDevice = 0x22,
    kProtoChipErase = 0x23,
    kProtoLoadAddress = 0x24,
    kProtoProgMulti = 0x27,
    kProtoGetCrc = 0x29,
    kProtoBoot = 0x30,

    // Rev 2 bootloader only
    kProtoChipVerify = 0x24,
    kProtoReadMulti = 0x28,

    kInfoBootloaderRev = 1,
    kBootloaderRevMin = 2,
    kBootloaderRevMax = 5,
    kInfoBoardId = 2,
    kInfoBoardRev = 3,
    kInfoFlashSize = 4,

    kProgMultiMax = 64,   // Must be a multiple of 4
    kReadMultiMax = 0x28  // Must be a multiple of 4; SiK radio caps at 0x28
  };

  QSerialPort _port;
  bool _sikRadio = false;
  bool _inBootloaderMode = false;  // false only for SiK radios still in command mode
  quint32 _boardId = 0;
  quint32 _boardFlashSize = 0;
  quint32 _bootloaderVersion = 0;
  quint32 _imageCrc = 0;
  QString _errorString;

  static const int kEraseTimeoutMs = 20000;
  static const int kRebootTimeoutMs = 10000;
  static const int kVerifyTimeoutMs = 5000;
  static const int kReadTimeoutMs = 2000;
  static const int kResponseTimeoutMs = 2000;
  static const int kFlashSizeSmall = 1032192;
  static const int kBootloaderVersionV2CorrectFlash = 5;
};
