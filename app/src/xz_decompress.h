#pragma once

#include <QByteArray>
#include <QString>

// .xz decompression, over the vendored XZ Embedded decoder
// (third_party/xz_embedded).
//
// PX4 keeps its parameter metadata on the flight controller as
// /etc/extras/parameters.json.xz; this turns the bytes MAVLink FTP brings
// back into the JSON itself. Decoder only - nothing here compresses.
namespace xzdecompress
{
// Empty on failure, with `error` set to why. `sizeLimit` caps the output so
// a corrupt or hostile stream cannot be made to allocate without bound -
// PX4's metadata is a few hundred kB.
QByteArray decompress(const QByteArray& compressed, QString* error = nullptr,
                      qint64 sizeLimit = 32 * 1024 * 1024);

// Whether the data starts with the .xz stream header magic. A file that is
// already plain JSON is passed through rather than refused.
bool looksLikeXz(const QByteArray& data);
}  // namespace xzdecompress
