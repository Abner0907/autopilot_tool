#pragma once

#include <QByteArray>
#include <QList>
#include <QObject>
#include <QString>
#include <QTextStream>

class QJsonObject;

// Firmware file loader, ported from QGroundControl's
// Vehicle/VehicleSetup/FirmwareImage.cc/h, trimmed to what this tool needs:
// the .px4/.apj JSON path here only extracts board_id/image_size/image (the
// parameter_xml/airframe_xml metadata fields QGC also embeds are dropped -
// this tool has no metadata cache to feed them into).
class FirmwareImage : public QObject
{
  Q_OBJECT
public:
  explicit FirmwareImage(QObject* parent = nullptr);

  // Loads the given image file. Supported formats: .px4, .apj, .bin, .ihx.
  // Emits statusMessage() with progress/diagnostic text while loading.
  //     boardId: board id (from Bootloader::getBoardInfo) the image will be
  //              flashed onto - used to validate .px4/.apj compatibility.
  //       force: flash a .px4/.apj whose board id doesn't match anyway,
  //              logging a warning instead of failing (px_uploader.py's
  //              --force).
  bool load(const QString& imageFilename, quint32 boardId, bool force = false);

  // Reads just the board id out of a .px4/.apj file, so the caller can
  // compare it against the connected board before committing to a flash.
  // Returns false for formats that carry no board id (.bin/.ihx) or if the
  // file can't be parsed.
  static bool peekBoardId(const QString& imageFilename, quint32& firmwareBoardId);

  quint32 imageSize() const { return _imageSize; }
  // true: the image is a flat block of flash bytes (.bin, and .px4/.apj
  // once its payload is decompressed), programmed with PROG_MULTI from
  // imageBytes(). false: Intel HEX (.ihx), programmed block by block from
  // ihxGetBlock().
  bool imageIsBinFormat() const { return _binFormat; }
  // The bytes to program, held in memory - nothing is written to disk
  // between loading the firmware file and flashing it.
  const QByteArray& imageBytes() const { return _imageBytes; }
  // The firmware file these bytes came from, for messages.
  QString imageFilename() const { return _imageFilename; }

  quint16 ihxBlockCount() const;
  bool ihxGetBlock(quint16 index, quint16& address, QByteArray& bytes) const;

  // true: firmwareId is compatible with the board actually connected (boardId)
  static bool isCompatible(quint32 boardId, quint32 firmwareId);

signals:
  void statusMessage(const QString& message);

private:
  bool _binLoad(const QString& filename);
  bool _px4Load(const QString& filename);
  bool _ihxLoad(const QString& filename);

  bool _readByteFromStream(QTextStream& stream, quint8& byte);
  bool _readWordFromStream(QTextStream& stream, quint16& word);
  bool _readBytesFromStream(QTextStream& stream, quint8 byteCount, QByteArray& bytes);

  bool _decompressImage(const QJsonObject& jsonObject, const QByteArray& jsonDocBytes, QByteArray& decompressedBytes);

  struct IntelHexBlock
  {
    quint16 address;
    QByteArray bytes;
  };

  bool _binFormat = false;
  bool _force = false;
  quint32 _boardId = 0;
  QByteArray _imageBytes;
  QString _imageFilename;
  QList<IntelHexBlock> _ihxBlocks;
  quint32 _imageSize = 0;

  static constexpr const char* kJsonBoardIdKey = "board_id";
  static constexpr const char* kJsonImageSizeKey = "image_size";
  static constexpr const char* kJsonImageKey = "image";
};
