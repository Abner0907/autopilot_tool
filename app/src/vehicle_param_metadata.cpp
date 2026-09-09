#include "vehicle_param_metadata.h"

#include "mavftp_downloader.h"
#include "param_metadata.h"
#include "xz_decompress.h"

namespace
{
// Where PX4 keeps the metadata for the firmware it is running.
constexpr const char* kMetadataPath = "/etc/extras/parameters.json.xz";
constexpr const char* kBundledStatus = "Descriptions: bundled PX4 metadata";
}  // namespace

QString VehicleParamMetadata::metadataPath()
{
  return kMetadataPath;
}

VehicleParamMetadata::VehicleParamMetadata(MavlinkReceiver* receiver, QObject* parent)
  : QObject(parent), _receiver(receiver), _statusText(kBundledStatus)
{
  _downloader = new MavftpDownloader(_receiver, this);
  connect(_downloader, &MavftpDownloader::finished, this, &VehicleParamMetadata::onDownloaded);
  connect(_downloader, &MavftpDownloader::error, this, &VehicleParamMetadata::onFailed);
  connect(_downloader, &MavftpDownloader::progress, this, [this](qint64 received, qint64 total) {
    if (total > 0)
    {
      setStatus(QString("Descriptions: downloading from the vehicle... %1%").arg(received * 100 / total),
                kMetadataPath, /*warning=*/false);
    }
  });

  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, [this]() {
    // A different vehicle - or the same one rebooted into other firmware -
    // describes its parameters differently, so what the last one said is
    // dropped rather than shown against this one's values.
    if (ParamMetadata::hasVehicleMetadata())
    {
      ParamMetadata::clearVehicleMetadata();
      emit metadataChanged();
    }
    _attempted = false;
    setStatus(kBundledStatus, QString(), /*warning=*/false);
    fetch(/*force=*/false);
  });
}

bool VehicleParamMetadata::isFetching() const
{
  return _downloader->isDownloading();
}

void VehicleParamMetadata::fetch(bool force)
{
  if (_downloader->isDownloading())
  {
    return;
  }
  if (!force && (ParamMetadata::hasVehicleMetadata() || _attempted))
  {
    return;
  }
  if (!_receiver->hasVehicle())
  {
    if (force)
    {
      setStatus(QString("%1 - no vehicle connected").arg(kBundledStatus), QString(), /*warning=*/true);
    }
    return;
  }

  _attempted = true;
  setStatus("Descriptions: downloading from the vehicle...", kMetadataPath, /*warning=*/false);
  _downloader->downloadFile(kMetadataPath);
}

void VehicleParamMetadata::onDownloaded(const QByteArray& compressed)
{
  // PX4 stores it .xz-compressed. A build that keeps it uncompressed is
  // read as-is rather than refused.
  QByteArray json = compressed;
  if (xzdecompress::looksLikeXz(compressed))
  {
    QString decompressError;
    json = xzdecompress::decompress(compressed, &decompressError);
    if (json.isEmpty())
    {
      setStatus(QString("%1 - the vehicle's copy could not be decompressed").arg(kBundledStatus),
                decompressError, /*warning=*/true);
      return;
    }
  }

  QString parseError;
  int version = 0;
  if (!ParamMetadata::setVehicleMetadata(json, &parseError, &version))
  {
    setStatus(QString("%1 - the vehicle's copy could not be read").arg(kBundledStatus), parseError,
              /*warning=*/true);
    return;
  }

  setStatus(QString("Descriptions: from the vehicle - %1 parameters described")
                .arg(ParamMetadata::vehicleParameterCount()),
            QString("%1 (schema version %2, %3 kB compressed)")
                .arg(kMetadataPath)
                .arg(version)
                .arg((compressed.size() + 1023) / 1024),
            /*warning=*/false);
  emit metadataChanged();
}

void VehicleParamMetadata::onFailed(const QString& message)
{
  // Not fatal: values come over the parameter protocol and are unaffected,
  // and the bundled metadata still describes the standard parameters. Say
  // which is being shown, and why.
  setStatus(QString("%1 - could not download the vehicle's copy").arg(kBundledStatus), message,
            /*warning=*/true);
}

void VehicleParamMetadata::setStatus(const QString& text, const QString& detail, bool warning)
{
  _statusText = text;
  _statusDetail = detail;
  _statusWarning = warning;
  emit statusChanged(text, detail, warning);
}
