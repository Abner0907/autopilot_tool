#include "firmware_bootloader.h"

#include "firmware_image.h"

#include <QElapsedTimer>
#include <QFile>
#include <QThread>

namespace
{
// Non-inverted zlib-polynomial CRC32, ported from QGroundControl's
// Utilities/QGC.cc (QGC::crc32) - note this is *not* the standard
// initial-0xFFFFFFFF/final-XOR CRC32 used by e.g. zlib's crc32(), it's the
// raw table walk the PX4 bootloader itself expects.
const quint32 kCrcTable[256] = {
    0x00000000, 0x77073096, 0xee0e612c, 0x990951ba, 0x076dc419, 0x706af48f, 0xe963a535, 0x9e6495a3,
    0x0edb8832, 0x79dcb8a4, 0xe0d5e91e, 0x97d2d988, 0x09b64c2b, 0x7eb17cbd, 0xe7b82d07, 0x90bf1d91,
    0x1db71064, 0x6ab020f2, 0xf3b97148, 0x84be41de, 0x1adad47d, 0x6ddde4eb, 0xf4d4b551, 0x83d385c7,
    0x136c9856, 0x646ba8c0, 0xfd62f97a, 0x8a65c9ec, 0x14015c4f, 0x63066cd9, 0xfa0f3d63, 0x8d080df5,
    0x3b6e20c8, 0x4c69105e, 0xd56041e4, 0xa2677172, 0x3c03e4d1, 0x4b04d447, 0xd20d85fd, 0xa50ab56b,
    0x35b5a8fa, 0x42b2986c, 0xdbbbc9d6, 0xacbcf940, 0x32d86ce3, 0x45df5c75, 0xdcd60dcf, 0xabd13d59,
    0x26d930ac, 0x51de003a, 0xc8d75180, 0xbfd06116, 0x21b4f4b5, 0x56b3c423, 0xcfba9599, 0xb8bda50f,
    0x2802b89e, 0x5f058808, 0xc60cd9b2, 0xb10be924, 0x2f6f7c87, 0x58684c11, 0xc1611dab, 0xb6662d3d,
    0x76dc4190, 0x01db7106, 0x98d220bc, 0xefd5102a, 0x71b18589, 0x06b6b51f, 0x9fbfe4a5, 0xe8b8d433,
    0x7807c9a2, 0x0f00f934, 0x9609a88e, 0xe10e9818, 0x7f6a0dbb, 0x086d3d2d, 0x91646c97, 0xe6635c01,
    0x6b6b51f4, 0x1c6c6162, 0x856530d8, 0xf262004e, 0x6c0695ed, 0x1b01a57b, 0x8208f4c1, 0xf50fc457,
    0x65b0d9c6, 0x12b7e950, 0x8bbeb8ea, 0xfcb9887c, 0x62dd1ddf, 0x15da2d49, 0x8cd37cf3, 0xfbd44c65,
    0x4db26158, 0x3ab551ce, 0xa3bc0074, 0xd4bb30e2, 0x4adfa541, 0x3dd895d7, 0xa4d1c46d, 0xd3d6f4fb,
    0x4369e96a, 0x346ed9fc, 0xad678846, 0xda60b8d0, 0x44042d73, 0x33031de5, 0xaa0a4c5f, 0xdd0d7cc9,
    0x5005713c, 0x270241aa, 0xbe0b1010, 0xc90c2086, 0x5768b525, 0x206f85b3, 0xb966d409, 0xce61e49f,
    0x5edef90e, 0x29d9c998, 0xb0d09822, 0xc7d7a8b4, 0x59b33d17, 0x2eb40d81, 0xb7bd5c3b, 0xc0ba6cad,
    0xedb88320, 0x9abfb3b6, 0x03b6e20c, 0x74b1d29a, 0xead54739, 0x9dd277af, 0x04db2615, 0x73dc1683,
    0xe3630b12, 0x94643b84, 0x0d6d6a3e, 0x7a6a5aa8, 0xe40ecf0b, 0x9309ff9d, 0x0a00ae27, 0x7d079eb1,
    0xf00f9344, 0x8708a3d2, 0x1e01f268, 0x6906c2fe, 0xf762575d, 0x806567cb, 0x196c3671, 0x6e6b06e7,
    0xfed41b76, 0x89d32be0, 0x10da7a5a, 0x67dd4acc, 0xf9b9df6f, 0x8ebeeff9, 0x17b7be43, 0x60b08ed5,
    0xd6d6a3e8, 0xa1d1937e, 0x38d8c2c4, 0x4fdff252, 0xd1bb67f1, 0xa6bc5767, 0x3fb506dd, 0x48b2364b,
    0xd80d2bda, 0xaf0a1b4c, 0x36034af6, 0x41047a60, 0xdf60efc3, 0xa867df55, 0x316e8eef, 0x4669be79,
    0xcb61b38c, 0xbc66831a, 0x256fd2a0, 0x5268e236, 0xcc0c7795, 0xbb0b4703, 0x220216b9, 0x5505262f,
    0xc5ba3bbe, 0xb2bd0b28, 0x2bb45a92, 0x5cb36a04, 0xc2d7ffa7, 0xb5d0cf31, 0x2cd99e8b, 0x5bdeae1d,
    0x9b64c2b0, 0xec63f226, 0x756aa39c, 0x026d930a, 0x9c0906a9, 0xeb0e363f, 0x72076785, 0x05005713,
    0x95bf4a82, 0xe2b87a14, 0x7bb12bae, 0x0cb61b38, 0x92d28e9b, 0xe5d5be0d, 0x7cdcefb7, 0x0bdbdf21,
    0x86d3d2d4, 0xf1d4e242, 0x68ddb3f8, 0x1fda836e, 0x81be16cd, 0xf6b9265b, 0x6fb077e1, 0x18b74777,
    0x88085ae6, 0xff0f6a70, 0x66063bca, 0x11010b5c, 0x8f659eff, 0xf862ae69, 0x616bffd3, 0x166ccf45,
    0xa00ae278, 0xd70dd2ee, 0x4e048354, 0x3903b3c2, 0xa7672661, 0xd06016f7, 0x4969474d, 0x3e6e77db,
    0xaed16a4a, 0xd9d65adc, 0x40df0b66, 0x37d83bf0, 0xa9bcae53, 0xdebb9ec5, 0x47b2cf7f, 0x30b5ffe9,
    0xbdbdf21c, 0xcabac28a, 0x53b39330, 0x24b4a3a6, 0xbad03605, 0xcdd70693, 0x54de5729, 0x23d967bf,
    0xb3667a2e, 0xc4614ab8, 0x5d681b02, 0x2a6f2b94, 0xb40bbe37, 0xc30c8ea1, 0x5a05df1b, 0x2d02ef8d};

quint32 crc32(const quint8* src, unsigned len, quint32 state)
{
  for (unsigned i = 0; i < len; i++)
  {
    state = kCrcTable[(state ^ src[i]) & 0xff] ^ (state >> 8);
  }
  return state;
}
}  // namespace

Bootloader::Bootloader(bool sikRadio, QObject* parent) : QObject(parent), _sikRadio(sikRadio) {}

bool Bootloader::open(const QString& portName)
{
  _port.setPortName(portName);
  _port.setBaudRate(QSerialPort::Baud115200);
  _port.setDataBits(QSerialPort::Data8);
  _port.setParity(QSerialPort::NoParity);
  _port.setStopBits(QSerialPort::OneStop);
  _port.setFlowControl(QSerialPort::NoFlowControl);

  if (!_port.open(QIODevice::ReadWrite))
  {
    _errorString = tr("Open failed on port %1: %2").arg(portName, _port.errorString());
    return false;
  }

  if (_sikRadio)
  {
    // Radios are slow to start up
    QThread::msleep(1000);
  }
  return true;
}

bool Bootloader::sendRebootToBootloader(const QString& portName, qint32 flightStackBaud, QString& errorString)
{
  // MAVLINK_MSG_ID_COMMAND_LONG / MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN with
  // param1=1 (reboot autopilot into bootloader), pre-baked as raw v1 frames
  // for target system id 1 and 0 - copied byte for byte from px_uploader.py's
  // MAVLINK_REBOOT_ID1/MAVLINK_REBOOT_ID0 so no MAVLink library is needed
  // just to reboot a board.
  static const quint8 kMavlinkRebootId1[] = {0xfe, 0x21, 0x72, 0xff, 0x00, 0x4c, 0x00, 0x00, 0x40, 0x40, 0x00,
                                             0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                             0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                             0x00, 0xf6, 0x00, 0x01, 0x00, 0x00, 0x53, 0x6b};
  static const quint8 kMavlinkRebootId0[] = {0xfe, 0x21, 0x45, 0xff, 0x00, 0x4c, 0x00, 0x00, 0x40, 0x40, 0x00,
                                             0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                             0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                             0x00, 0xf6, 0x00, 0x00, 0x00, 0x00, 0xcc, 0x37};
  static const char kNshInit[] = "\r\r\r";
  static const char kNshRebootBl[] = "reboot -b\n";
  static const char kNshReboot[] = "reboot\n";

  QSerialPort port;
  port.setPortName(portName);
  port.setBaudRate(flightStackBaud);
  port.setDataBits(QSerialPort::Data8);
  port.setParity(QSerialPort::NoParity);
  port.setStopBits(QSerialPort::OneStop);
  port.setFlowControl(QSerialPort::NoFlowControl);

  if (!port.open(QIODevice::ReadWrite))
  {
    errorString = tr("Open failed on port %1: %2").arg(portName, port.errorString());
    return false;
  }

  port.clear();

  // Each command is sent repeatedly: a board that is busy booting, or is
  // mid-line on its NSH console, will drop the first ones.
  const auto send = [&port](const char* data, int size)
  {
    port.write(data, size);
    port.waitForBytesWritten(500);
    QThread::msleep(50);
  };

  for (int i = 0; i < 3; i++)
  {
    send(reinterpret_cast<const char*>(kMavlinkRebootId1), sizeof(kMavlinkRebootId1));
    send(reinterpret_cast<const char*>(kMavlinkRebootId0), sizeof(kMavlinkRebootId0));
  }
  for (int i = 0; i < 3; i++)
  {
    send(kNshInit, int(sizeof(kNshInit)) - 1);
    send(kNshRebootBl, int(sizeof(kNshRebootBl)) - 1);
  }
  for (int i = 0; i < 3; i++)
  {
    send(kNshInit, int(sizeof(kNshInit)) - 1);
    send(kNshReboot, int(sizeof(kNshReboot)) - 1);
  }

  port.flush();
  // Let the board act on the last command before the port disappears.
  QThread::msleep(200);
  port.close();
  return true;
}

QString Bootloader::_getNextLine(int timeoutMs)
{
  QString line;
  QElapsedTimer timeout;
  bool foundCr = false;

  timeout.start();
  while (timeout.elapsed() < timeoutMs)
  {
    char oneChar;
    _port.waitForReadyRead(100);
    if (_port.read(&oneChar, 1) > 0)
    {
      if (oneChar == '\r')
      {
        foundCr = true;
        continue;
      }
      else if (oneChar == '\n' && foundCr)
      {
        return line;
      }
      line += oneChar;
    }
  }

  return QString();
}

bool Bootloader::getBoardInfo(quint32& bootloaderVersion, quint32& boardId, quint32& flashSize)
{
  if (_sikRadio)
  {
    // Try sync to see if already in bootloader mode
    _sync();
    if (_inBootloaderMode)
    {
      if (!_get3drRadioBoardId(_boardId))
      {
        goto Error;
      }
    }
    else
    {
      _port.readAll();
      _port.setBaudRate(QSerialPort::Baud57600);
      // Put radio into command mode
      _write("+++");
      if (!_port.waitForReadyRead(2000))
      {
        _errorString = tr("Unable to put radio into command mode +++");
        goto Error;
      }
      QByteArray bytes = _port.readAll();
      if (!bytes.contains("OK"))
      {
        _errorString = tr("Radio did not respond to command mode");
        goto Error;
      }

      // Use ATI2 command to get board id
      _write("ATI2\r\n");
      QString echo = _getNextLine(2000);
      if (echo.isEmpty() || echo != "ATI2")
      {
        _errorString = tr("Radio did not respond to ATI2 command");
        goto Error;
      }
      QString boardIdStr = _getNextLine(2000);
      bool ok = false;
      _boardId = boardIdStr.toUInt(&ok);
      if (boardIdStr.isEmpty() || !ok)
      {
        _errorString = tr("Radio did not return board id");
        goto Error;
      }
    }
    bootloaderVersion = 0;
    boardId = _boardId;
    flashSize = 0;
    return true;
  }
  else
  {
    if (!_sync())
    {
      goto Error;
    }
    if (!_protoGetDevice(kInfoBootloaderRev, _bootloaderVersion))
    {
      goto Error;
    }
    if (_bootloaderVersion < kBootloaderRevMin || _bootloaderVersion > kBootloaderRevMax)
    {
      _errorString = tr("Found unsupported bootloader version: %1").arg(_bootloaderVersion);
      goto Error;
    }
    if (!_protoGetDevice(kInfoBoardId, _boardId))
    {
      goto Error;
    }
    if (!_protoGetDevice(kInfoFlashSize, _boardFlashSize))
    {
      goto Error;
    }

    // Older V2 boards have large flash space but a silicon error which prevents it from being
    // used. Bootloader v5+ correctly reports this; older bootloaders don't, so treat them as V3.
    if (_boardId == boardIdPX4FMUV2 && _bootloaderVersion >= kBootloaderVersionV2CorrectFlash &&
        _boardFlashSize > kFlashSizeSmall)
    {
      _boardId = boardIdPX4FMUV3;
    }

    bootloaderVersion = _bootloaderVersion;
    boardId = _boardId;
    flashSize = _boardFlashSize;
    return true;
  }

Error:
  _errorString.prepend(tr("Get Board Info: "));
  return false;
}

bool Bootloader::initFlashSequence()
{
  if (_sikRadio && !_inBootloaderMode)
  {
    _write("AT&UPDATE\r\n");
    if (!_port.waitForReadyRead(1500))
    {
      _errorString = tr("Unable to reboot radio (ready read)");
      return false;
    }
    _port.setBaudRate(QSerialPort::Baud115200);

    if (!_sync())
    {
      return false;
    }
  }
  return true;
}

bool Bootloader::erase()
{
  // Erase is slow, need a larger timeout
  if (!_sendCommand(kProtoChipErase, kEraseTimeoutMs))
  {
    _errorString = tr("Erase failed: %1").arg(_errorString);
    return false;
  }
  return true;
}

bool Bootloader::program(const FirmwareImage* image)
{
  if (image->imageIsBinFormat())
  {
    return _binProgram(image);
  }
  else
  {
    return _ihxProgram(image);
  }
}

bool Bootloader::reboot()
{
  bool success;
  if (_sikRadio && !_inBootloaderMode)
  {
    _port.readAll();
    success = _write("ATZ\r\n");
  }
  else
  {
    success = _write(kProtoBoot) && _write(kProtoEoc);
  }
  _port.flush();
  if (success)
  {
    QThread::msleep(1000);
  }
  return success;
}

bool Bootloader::_write(const char* data) { return _write(reinterpret_cast<const quint8*>(data), qstrlen(data)); }

bool Bootloader::_write(const quint8* data, qint64 maxSize)
{
  qint64 bytesWritten = _port.write(reinterpret_cast<const char*>(data), maxSize);
  if (bytesWritten == -1)
  {
    _errorString = tr("Write failed: %1").arg(_port.errorString());
    return false;
  }
  if (bytesWritten != maxSize)
  {
    _errorString = tr("Incorrect number of bytes returned for write: actual(%1) expected(%2)")
                       .arg(bytesWritten)
                       .arg(maxSize);
    return false;
  }
  return true;
}

bool Bootloader::_write(quint8 byte)
{
  quint8 buf[1] = {byte};
  return _write(buf, 1);
}

bool Bootloader::_read(quint8* data, qint64 bytesExpected, int readTimeoutMs)
{
  QElapsedTimer timeout;
  timeout.start();
  while (_port.bytesAvailable() < bytesExpected)
  {
    if (timeout.elapsed() > readTimeoutMs)
    {
      _errorString = tr("Timeout waiting for bytes to be available");
      return false;
    }
    _port.waitForReadyRead(100);
  }

  qint64 bytesRead = _port.read(reinterpret_cast<char*>(data), bytesExpected);
  if (bytesRead != bytesExpected)
  {
    _errorString = tr("Read failed: error: %1").arg(_port.errorString());
    return false;
  }
  return true;
}

bool Bootloader::_getCommandResponse(int responseTimeoutMs)
{
  quint8 response[2];

  if (!_read(response, 2, responseTimeoutMs))
  {
    _errorString.prepend(tr("Get Command Response: "));
    return false;
  }

  if (response[0] != kProtoInSync)
  {
    _errorString = tr("Invalid sync response: 0x%1 0x%2")
                       .arg(response[0], 2, 16, QLatin1Char('0'))
                       .arg(response[1], 2, 16, QLatin1Char('0'));
    return false;
  }
  else if (response[0] == kProtoInSync && response[1] == kProtoBadSiliconRev)
  {
    _errorString = tr(
        "This board is using a microcontroller with faulty silicon and an incorrect "
        "configuration and should be put out of service.");
    return false;
  }
  else if (response[1] != kProtoOk)
  {
    QString responseCode = tr("Unknown response code");
    if (response[1] == kProtoFailed)
    {
      responseCode = "PROTO_FAILED";
    }
    else if (response[1] == kProtoInvalid)
    {
      responseCode = "PROTO_INVALID";
    }
    _errorString = tr("Command failed: 0x%1 (%2)").arg(response[1], 2, 16, QLatin1Char('0')).arg(responseCode);
    return false;
  }

  return true;
}

bool Bootloader::_protoGetDevice(quint8 param, quint32& value)
{
  quint8 buf[3] = {kProtoGetDevice, param, kProtoEoc};

  if (!_write(buf, sizeof(buf)))
  {
    goto Error;
  }
  if (!_read(reinterpret_cast<quint8*>(&value), sizeof(value)))
  {
    goto Error;
  }
  if (!_getCommandResponse())
  {
    goto Error;
  }
  return true;

Error:
  _errorString.prepend(tr("Get Device: "));
  return false;
}

bool Bootloader::_sendCommand(quint8 cmd, int responseTimeoutMs)
{
  quint8 buf[2] = {cmd, kProtoEoc};

  if (!_write(buf, 2))
  {
    goto Error;
  }
  _port.flush();

  if (!_getCommandResponse(responseTimeoutMs))
  {
    goto Error;
  }
  return true;

Error:
  _errorString.prepend(tr("Send Command: "));
  return false;
}

bool Bootloader::_binProgram(const FirmwareImage* image)
{
  QFile firmwareFile(image->binFilename());
  if (!firmwareFile.open(QIODevice::ReadOnly))
  {
    _errorString = tr("Unable to open firmware file %1: %2").arg(image->binFilename(), firmwareFile.errorString());
    return false;
  }
  quint32 imageSize = static_cast<quint32>(firmwareFile.size());

  quint8 imageBuf[kProgMultiMax];
  quint32 bytesSent = 0;
  _imageCrc = 0;

  while (bytesSent < imageSize)
  {
    int bytesToSend = static_cast<int>(imageSize - bytesSent);
    if (bytesToSend > static_cast<int>(sizeof(imageBuf)))
    {
      bytesToSend = static_cast<int>(sizeof(imageBuf));
    }

    int bytesRead = firmwareFile.read(reinterpret_cast<char*>(imageBuf), bytesToSend);
    if (bytesRead == -1 || bytesRead != bytesToSend)
    {
      _errorString = tr("Firmware file read failed: %1").arg(firmwareFile.errorString());
      return false;
    }

    bool failed = true;
    if (_write(kProtoProgMulti) && _write(static_cast<quint8>(bytesToSend)) && _write(imageBuf, bytesToSend) &&
        _write(kProtoEoc))
    {
      if (_getCommandResponse())
      {
        failed = false;
      }
    }
    if (failed)
    {
      _errorString = tr("Flash failed: %1 at address 0x%2").arg(_errorString).arg(bytesSent, 8, 16, QLatin1Char('0'));
      return false;
    }

    bytesSent += bytesToSend;

    // Calculate the CRC now so we can test it after the board is flashed.
    _imageCrc = crc32(imageBuf, bytesToSend, _imageCrc);

    emit updateProgress(bytesSent, imageSize);
  }
  firmwareFile.close();

  // The board computes its CRC over the entire flash size, remainder filled with 0xFF.
  while (bytesSent < _boardFlashSize)
  {
    const quint8 fill = 0xFF;
    _imageCrc = crc32(&fill, 1, _imageCrc);
    bytesSent++;
  }

  return true;
}

bool Bootloader::_ihxProgram(const FirmwareImage* image)
{
  quint32 imageSize = image->imageSize();
  quint32 bytesSent = 0;

  for (quint16 index = 0; index < image->ihxBlockCount(); index++)
  {
    bool failed;
    quint16 flashAddress;
    QByteArray bytes;

    if (!image->ihxGetBlock(index, flashAddress, bytes))
    {
      _errorString = tr("Unable to retrieve block from ihx: index %1").arg(index);
      return false;
    }

    // Set flash address
    failed = true;
    if (_write(kProtoLoadAddress) && _write(flashAddress & 0xFF) && _write((flashAddress >> 8) & 0xFF) &&
        _write(kProtoEoc))
    {
      _port.flush();
      if (_getCommandResponse())
      {
        failed = false;
      }
    }
    if (failed)
    {
      _errorString = tr("Unable to set flash start address: 0x%1").arg(flashAddress, 8, 16, QLatin1Char('0'));
      return false;
    }

    // Flash
    int bytesIndex = 0;
    int bytesLeftToWrite = bytes.length();

    while (bytesLeftToWrite > 0)
    {
      quint8 bytesToWrite = (bytesLeftToWrite > kProgMultiMax) ? static_cast<quint8>(kProgMultiMax)
                                                                : static_cast<quint8>(bytesLeftToWrite);

      failed = true;
      if (_write(kProtoProgMulti) && _write(bytesToWrite) &&
          _write(reinterpret_cast<const quint8*>(bytes.constData()) + bytesIndex, bytesToWrite) && _write(kProtoEoc))
      {
        _port.flush();
        if (_getCommandResponse())
        {
          failed = false;
        }
      }
      if (failed)
      {
        _errorString =
            tr("Flash failed: %1 at address 0x%2").arg(_errorString).arg(flashAddress, 8, 16, QLatin1Char('0'));
        return false;
      }

      bytesIndex += bytesToWrite;
      bytesLeftToWrite -= bytesToWrite;
      bytesSent += bytesToWrite;

      emit updateProgress(bytesSent, imageSize);
    }
  }

  return true;
}

bool Bootloader::verify(const FirmwareImage* image)
{
  bool ret;

  if (!image->imageIsBinFormat() || _bootloaderVersion <= 2)
  {
    ret = _verifyBytes(image);
  }
  else
  {
    ret = _verifyCrc();
  }

  reboot();

  return ret;
}

bool Bootloader::_verifyBytes(const FirmwareImage* image)
{
  if (image->imageIsBinFormat())
  {
    return _binVerifyBytes(image);
  }
  else
  {
    return _ihxVerifyBytes(image);
  }
}

bool Bootloader::_binVerifyBytes(const FirmwareImage* image)
{
  QFile firmwareFile(image->binFilename());
  if (!firmwareFile.open(QIODevice::ReadOnly))
  {
    _errorString = tr("Unable to open firmware file %1: %2").arg(image->binFilename(), firmwareFile.errorString());
    return false;
  }
  quint32 imageSize = static_cast<quint32>(firmwareFile.size());

  if (!_sendCommand(kProtoChipVerify))
  {
    return false;
  }

  quint8 fileBuf[kReadMultiMax];
  quint8 readBuf[kReadMultiMax];
  quint32 bytesVerified = 0;

  while (bytesVerified < imageSize)
  {
    int bytesToRead = static_cast<int>(imageSize - bytesVerified);
    if (bytesToRead > static_cast<int>(sizeof(readBuf)))
    {
      bytesToRead = static_cast<int>(sizeof(readBuf));
    }

    int bytesRead = firmwareFile.read(reinterpret_cast<char*>(fileBuf), bytesToRead);
    if (bytesRead == -1 || bytesRead != bytesToRead)
    {
      _errorString = tr("Firmware file read failed: %1").arg(firmwareFile.errorString());
      return false;
    }

    bool failed = true;
    if (_write(kProtoReadMulti) && _write(static_cast<quint8>(bytesToRead)) && _write(kProtoEoc))
    {
      _port.flush();
      if (_read(readBuf, bytesToRead))
      {
        if (_getCommandResponse())
        {
          failed = false;
        }
      }
    }
    if (failed)
    {
      _errorString = tr("Read failed: %1 at address: 0x%2").arg(_errorString).arg(bytesVerified, 8, 16, QLatin1Char('0'));
      return false;
    }

    for (int i = 0; i < bytesToRead; i++)
    {
      if (fileBuf[i] != readBuf[i])
      {
        _errorString = tr("Compare failed: expected(0x%1) actual(0x%2) at address: 0x%3")
                           .arg(fileBuf[i], 2, 16, QLatin1Char('0'))
                           .arg(readBuf[i], 2, 16, QLatin1Char('0'))
                           .arg(bytesVerified + i, 8, 16, QLatin1Char('0'));
        return false;
      }
    }

    bytesVerified += bytesToRead;

    emit updateProgress(bytesVerified, imageSize);
  }

  firmwareFile.close();

  return true;
}

bool Bootloader::_ihxVerifyBytes(const FirmwareImage* image)
{
  quint32 imageSize = image->imageSize();
  quint32 bytesVerified = 0;

  for (quint16 index = 0; index < image->ihxBlockCount(); index++)
  {
    bool failed;
    quint16 readAddress;
    QByteArray imageBytes;

    if (!image->ihxGetBlock(index, readAddress, imageBytes))
    {
      _errorString = tr("Unable to retrieve block from ihx: index %1").arg(index);
      return false;
    }

    // Set read address
    failed = true;
    if (_write(kProtoLoadAddress) && _write(readAddress & 0xFF) && _write((readAddress >> 8) & 0xFF) &&
        _write(kProtoEoc))
    {
      _port.flush();
      if (_getCommandResponse())
      {
        failed = false;
      }
    }
    if (failed)
    {
      _errorString = tr("Unable to set read start address: 0x%1").arg(readAddress, 8, 16, QLatin1Char('0'));
      return false;
    }

    // Read back
    int bytesIndex = 0;
    int bytesLeftToRead = imageBytes.length();

    while (bytesLeftToRead > 0)
    {
      quint8 bytesToRead = (bytesLeftToRead > kReadMultiMax) ? static_cast<quint8>(kReadMultiMax)
                                                              : static_cast<quint8>(bytesLeftToRead);
      quint8 readBuf[kReadMultiMax];

      failed = true;
      if (_write(kProtoReadMulti) && _write(bytesToRead) && _write(kProtoEoc))
      {
        _port.flush();
        if (_read(readBuf, bytesToRead))
        {
          if (_getCommandResponse())
          {
            failed = false;
          }
        }
      }
      if (failed)
      {
        _errorString = tr("Read failed: %1 at address: 0x%2").arg(_errorString).arg(readAddress, 8, 16, QLatin1Char('0'));
        return false;
      }

      // Compare
      for (int i = 0; i < bytesToRead; i++)
      {
        if (static_cast<quint8>(imageBytes[bytesIndex + i]) != readBuf[i])
        {
          _errorString = tr("Compare failed: expected(0x%1) actual(0x%2) at address: 0x%3")
                             .arg(static_cast<quint8>(imageBytes[bytesIndex + i]), 2, 16, QLatin1Char('0'))
                             .arg(readBuf[i], 2, 16, QLatin1Char('0'))
                             .arg(readAddress + i, 8, 16, QLatin1Char('0'));
          return false;
        }
      }

      bytesVerified += bytesToRead;
      bytesIndex += bytesToRead;
      bytesLeftToRead -= bytesToRead;

      emit updateProgress(bytesVerified, imageSize);
    }
  }

  return true;
}

bool Bootloader::_verifyCrc()
{
  quint8 buf[2] = {kProtoGetCrc, kProtoEoc};
  quint32 flashCrc;

  bool failed = true;
  if (_write(buf, 2))
  {
    _port.flush();
    if (_read(reinterpret_cast<quint8*>(&flashCrc), sizeof(flashCrc), kVerifyTimeoutMs))
    {
      if (_getCommandResponse())
      {
        failed = false;
      }
    }
  }
  if (failed)
  {
    return false;
  }

  if (_imageCrc != flashCrc)
  {
    _errorString =
        tr("CRC mismatch: board(0x%1) file(0x%2)").arg(flashCrc, 8, 16, QLatin1Char('0')).arg(_imageCrc, 8, 16, QLatin1Char('0'));
    return false;
  }

  return true;
}

bool Bootloader::_syncWorker()
{
  if (_sendCommand(kProtoGetSync))
  {
    _inBootloaderMode = true;
    return true;
  }
  else
  {
    _errorString.prepend("Sync: ");
    return false;
  }
}

bool Bootloader::_sync()
{
  // Sometimes getting sync is flaky, try a few times
  _port.readAll();
  bool success = false;
  for (int i = 0; i < 3; i++)
  {
    success = _syncWorker();
    if (success)
    {
      return true;
    }
  }
  return success;
}

bool Bootloader::_get3drRadioBoardId(quint32& boardId)
{
  quint8 buf[2] = {kProtoGetDevice, kProtoEoc};

  if (!_write(buf, sizeof(buf)))
  {
    goto Error;
  }
  _port.flush();

  if (!_read(buf, 2))
  {
    goto Error;
  }
  if (!_getCommandResponse())
  {
    goto Error;
  }

  boardId = buf[0];
  _bootloaderVersion = 0;
  _boardFlashSize = 0;

  return true;

Error:
  _errorString.prepend(tr("Get Board Id: "));
  return false;
}
