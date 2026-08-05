#include "firmware_image.h"

#include "firmware_bootloader.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>

FirmwareImage::FirmwareImage(QObject* parent) : QObject(parent) {}

bool FirmwareImage::load(const QString& imageFilename, quint32 boardId, bool force)
{
  _imageSize = 0;
  _boardId = boardId;
  _force = force;

  if (imageFilename.endsWith(".bin", Qt::CaseInsensitive))
  {
    _binFormat = true;
    return _binLoad(imageFilename);
  }
  else if (imageFilename.endsWith(".px4", Qt::CaseInsensitive) || imageFilename.endsWith(".apj", Qt::CaseInsensitive))
  {
    _binFormat = true;
    return _px4Load(imageFilename);
  }
  else if (imageFilename.endsWith(".ihx", Qt::CaseInsensitive))
  {
    _binFormat = false;
    return _ihxLoad(imageFilename);
  }
  else
  {
    emit statusMessage(tr("Unsupported file format: %1").arg(imageFilename));
    return false;
  }
}

bool FirmwareImage::_readByteFromStream(QTextStream& stream, quint8& byte)
{
  QString hex = stream.read(2);
  if (hex.length() != 2)
  {
    return false;
  }
  bool success;
  byte = static_cast<quint8>(hex.toInt(&success, 16));
  return success;
}

bool FirmwareImage::_readWordFromStream(QTextStream& stream, quint16& word)
{
  QString hex = stream.read(4);
  if (hex.length() != 4)
  {
    return false;
  }
  bool success;
  word = static_cast<quint16>(hex.toInt(&success, 16));
  return success;
}

bool FirmwareImage::_readBytesFromStream(QTextStream& stream, quint8 byteCount, QByteArray& bytes)
{
  bytes.clear();
  while (byteCount)
  {
    quint8 byte;
    if (!_readByteFromStream(stream, byte))
    {
      return false;
    }
    bytes += static_cast<char>(byte);
    byteCount--;
  }
  return true;
}

bool FirmwareImage::_ihxLoad(const QString& ihxFilename)
{
  _imageSize = 0;
  _ihxBlocks.clear();

  QFile ihxFile(ihxFilename);
  if (!ihxFile.open(QIODevice::ReadOnly | QIODevice::Text))
  {
    emit statusMessage(tr("Unable to open firmware file %1, error: %2").arg(ihxFilename, ihxFile.errorString()));
    return false;
  }

  QTextStream stream(&ihxFile);

  while (true)
  {
    if (stream.read(1) != ":")
    {
      emit statusMessage(tr("Incorrectly formatted .ihx file, line does not begin with :"));
      return false;
    }

    quint8 blockByteCount;
    quint16 address;
    quint8 recordType;
    QByteArray bytes;
    quint8 crc;

    if (!_readByteFromStream(stream, blockByteCount) || !_readWordFromStream(stream, address) ||
        !_readByteFromStream(stream, recordType) || !_readBytesFromStream(stream, blockByteCount, bytes) ||
        !_readByteFromStream(stream, crc))
    {
      emit statusMessage(tr("Incorrectly formatted line in .ihx file, line too short"));
      return false;
    }
    Q_UNUSED(crc)

    if (!(recordType == 0 || recordType == 1))
    {
      emit statusMessage(tr("Unsupported record type in file: %1").arg(recordType));
      return false;
    }

    if (recordType == 0)
    {
      bool appendToLastBlock = false;

      if (_ihxBlocks.length())
      {
        int lastBlockIndex = _ihxBlocks.length() - 1;
        if (_ihxBlocks[lastBlockIndex].address + _ihxBlocks[lastBlockIndex].bytes.length() == address)
        {
          appendToLastBlock = true;
        }
      }

      if (appendToLastBlock)
      {
        _ihxBlocks[_ihxBlocks.length() - 1].bytes += bytes;
      }
      else
      {
        IntelHexBlock block;
        block.address = address;
        block.bytes = bytes;
        _ihxBlocks += block;
      }

      _imageSize += blockByteCount;
    }
    else if (recordType == 1)
    {
      // EOF
      break;
    }

    // Move to next line
    stream.readLine();
  }

  ihxFile.close();

  return true;
}

bool FirmwareImage::peekBoardId(const QString& imageFilename, quint32& firmwareBoardId)
{
  if (!imageFilename.endsWith(".px4", Qt::CaseInsensitive) && !imageFilename.endsWith(".apj", Qt::CaseInsensitive))
  {
    // .bin/.ihx images carry no board id, so there is nothing to check them against.
    return false;
  }

  QFile px4File(imageFilename);
  if (!px4File.open(QIODevice::ReadOnly | QIODevice::Text))
  {
    return false;
  }
  QJsonDocument doc = QJsonDocument::fromJson(px4File.readAll());
  px4File.close();

  if (doc.isNull() || !doc.isObject() || !doc.object().contains(kJsonBoardIdKey))
  {
    return false;
  }

  firmwareBoardId = static_cast<quint32>(doc.object().value(kJsonBoardIdKey).toInt());
  return true;
}

bool FirmwareImage::isCompatible(quint32 boardId, quint32 firmwareId)
{
  if (boardId == firmwareId)
  {
    return true;
  }
  switch (boardId)
  {
    case Bootloader::boardIdPX4FMUV3:
      if (firmwareId == 9)
      {
        return true;
      }
      break;
    default:
      break;
  }
  return false;
}

bool FirmwareImage::_px4Load(const QString& imageFilename)
{
  _imageSize = 0;

  QFile px4File(imageFilename);
  if (!px4File.open(QIODevice::ReadOnly | QIODevice::Text))
  {
    emit statusMessage(tr("Unable to open firmware file %1, error: %2").arg(imageFilename, px4File.errorString()));
    return false;
  }

  QByteArray bytes = px4File.readAll();
  px4File.close();
  QJsonDocument doc = QJsonDocument::fromJson(bytes);

  if (doc.isNull())
  {
    emit statusMessage(tr("Supplied file is not a valid JSON document"));
    return false;
  }

  QJsonObject px4Json = doc.object();

  if (!px4Json.contains(kJsonBoardIdKey) || !px4Json.contains(kJsonImageKey) || !px4Json.contains(kJsonImageSizeKey))
  {
    emit statusMessage(tr("Firmware file missing required board_id/image/image_size key"));
    return false;
  }

  quint32 firmwareBoardId = static_cast<quint32>(px4Json.value(kJsonBoardIdKey).toInt());
  if (!isCompatible(_boardId, firmwareBoardId))
  {
    if (!_force)
    {
      emit statusMessage(tr("Firmware board id does not match connected hardware board id: %1 != %2")
                             .arg(firmwareBoardId)
                             .arg(_boardId));
      return false;
    }
    emit statusMessage(tr("WARNING: forced flash - firmware board id %1 does not match hardware board id %2")
                           .arg(firmwareBoardId)
                           .arg(_boardId));
  }

  QByteArray decompressedBytes;
  if (!_decompressImage(px4Json, bytes, decompressedBytes))
  {
    return false;
  }

  // Pad image to 4-byte boundary
  while ((decompressedBytes.length() % 4) != 0)
  {
    decompressedBytes.append(static_cast<char>(static_cast<unsigned char>(0xFF)));
  }

  // Store decompressed image file next to the original firmware file
  QDir imageDir = QFileInfo(imageFilename).dir();
  // QString decompressFilename = imageDir.filePath(QFileInfo(imageFilename).completeBaseName() + ".flash.bin");

  // QFile decompressFile(decompressFilename);
  // if (!decompressFile.open(QIODevice::WriteOnly | QIODevice::Truncate))
  // {
  //   emit statusMessage(
  //       tr("Unable to open decompressed file %1 for writing, error: %2").arg(decompressFilename, decompressFile.errorString()));
  //   return false;
  // }

  // qint64 bytesWritten = decompressFile.write(decompressedBytes);
  // if (bytesWritten != decompressedBytes.length())
  // {
  //   emit statusMessage(tr("Write failed for decompressed image file, error: %1").arg(decompressFile.errorString()));
  //   return false;
  // }
  // decompressFile.close();

  // _imageSize = static_cast<quint32>(decompressedBytes.length());
  _binFilename = imageDir.filePath(QFileInfo(imageFilename).completeBaseName() + ".px4");;

  return true;
}

bool FirmwareImage::_decompressImage(const QJsonObject& jsonObject, const QByteArray& jsonDocBytes,
                                      QByteArray& decompressedBytes)
{
  if (!jsonObject.contains(kJsonImageSizeKey))
  {
    emit statusMessage(tr("Firmware file missing %1 key").arg(kJsonImageSizeKey));
    return false;
  }
  int decompressedSize = jsonObject.value(QString(kJsonImageSizeKey)).toInt();
  if (decompressedSize == 0)
  {
    emit statusMessage(tr("Firmware file has invalid decompressed size for %1").arg(kJsonImageSizeKey));
    return false;
  }

  // Qt's JSON string handling can mangle very large strings (18K/25K+), so rather than trust
  // QJsonObject::value() for the (possibly multi-megabyte, base64-encoded) image blob, find it
  // by splitting the raw document text - the same workaround QGroundControl uses.
  QStringList parts = QString(jsonDocBytes).split(QString("\"%1\": \"").arg(kJsonImageKey));
  if (parts.length() == 1)
  {
    emit statusMessage(tr("Could not find compressed bytes for %1 in firmware file").arg(kJsonImageKey));
    return false;
  }
  parts = parts.last().split("\"");
  if (parts.length() == 1)
  {
    emit statusMessage(tr("Incorrectly formed compressed bytes section for %1 in firmware file").arg(kJsonImageKey));
    return false;
  }

  // qUncompress requires the decompressed size as a 4-byte big-endian prefix.
  QByteArray raw;
  raw.append(static_cast<char>((decompressedSize >> 24) & 0xFF));
  raw.append(static_cast<char>((decompressedSize >> 16) & 0xFF));
  raw.append(static_cast<char>((decompressedSize >> 8) & 0xFF));
  raw.append(static_cast<char>((decompressedSize >> 0) & 0xFF));

  QByteArray raw64 = parts.first().toUtf8();
  raw.append(QByteArray::fromBase64(raw64));
  decompressedBytes = qUncompress(raw);

  if (decompressedBytes.length() == 0)
  {
    emit statusMessage(tr("Firmware file has 0 length %1").arg(kJsonImageKey));
    return false;
  }
  if (decompressedBytes.length() != decompressedSize)
  {
    emit statusMessage(tr("Size for decompressed %1 does not match stored size: expected(%2) actual(%3)")
                            .arg(kJsonImageKey)
                            .arg(decompressedSize)
                            .arg(decompressedBytes.length()));
    return false;
  }

  return true;
}

quint16 FirmwareImage::ihxBlockCount() const { return static_cast<quint16>(_ihxBlocks.length()); }

bool FirmwareImage::ihxGetBlock(quint16 index, quint16& address, QByteArray& bytes) const
{
  address = 0;
  bytes.clear();

  if (index < ihxBlockCount())
  {
    address = _ihxBlocks[index].address;
    bytes = _ihxBlocks[index].bytes;
    return true;
  }
  return false;
}

bool FirmwareImage::_binLoad(const QString& imageFilename)
{
  QFile binFile(imageFilename);
  if (!binFile.open(QIODevice::ReadOnly))
  {
    emit statusMessage(tr("Unable to open firmware file %1, error: %2").arg(imageFilename, binFile.errorString()));
    return false;
  }

  _imageSize = static_cast<quint32>(binFile.size());
  binFile.close();

  _binFilename = imageFilename;

  return true;
}
