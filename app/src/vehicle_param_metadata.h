#pragma once

#include <QByteArray>
#include <QObject>
#include <QString>

#include "mavlink_receiver.h"

class MavftpDownloader;

// Fetches the connected vehicle's own parameter metadata and loads it into
// ParamMetadata, so every part of the app that describes a parameter - the
// Parameter Viewer's Description column, the per-parameter editor, the
// quick parameter panel - is describing the firmware that is actually
// running rather than the parameters.xml bundled with this build.
//
// PX4 keeps that metadata on the flight controller as
// /etc/extras/parameters.json.xz; it is read over MAVLink FTP across
// whichever link is connected (serial, UDP or TCP) and decompressed here.
//
// One of these is owned by MainWindow and shared, rather than one per
// window: the metadata is process-wide state (ParamMetadata), the download
// is worth doing once per vehicle, and the panel that shows parameters on
// the main window needs it whether or not the Parameter Viewer was ever
// opened.
class VehicleParamMetadata : public QObject
{
  Q_OBJECT
public:
  explicit VehicleParamMetadata(MavlinkReceiver* receiver, QObject* parent = nullptr);

  // Starts a download unless one is already running. Without `force`, it
  // also does nothing when the metadata is already loaded or an attempt
  // has already failed for this vehicle - that keeps every Refresh from
  // re-downloading it, while the Parameter Viewer's button (force = true)
  // can ask again after the vehicle is reflashed.
  void fetch(bool force);
  bool isFetching() const;

  // What to show about where the descriptions are coming from. `detail` is
  // the file/error behind it, suitable for a tooltip.
  QString statusText() const { return _statusText; }
  QString statusDetail() const { return _statusDetail; }
  bool statusIsWarning() const { return _statusWarning; }

  static QString metadataPath();

signals:
  // Any change to the three status fields above.
  void statusChanged(const QString& text, const QString& detail, bool warning);
  // The vehicle's metadata is now the one ParamMetadata answers from, or
  // has just been dropped (on a new vehicle) - either way, anything
  // showing a description should read it again.
  void metadataChanged();

private slots:
  void onDownloaded(const QByteArray& compressed);
  void onFailed(const QString& message);

private:
  void setStatus(const QString& text, const QString& detail, bool warning);

  MavlinkReceiver* _receiver;
  MavftpDownloader* _downloader;
  bool _attempted = false;

  QString _statusText;
  QString _statusDetail;
  bool _statusWarning = false;
};
