#pragma once

#include <QByteArray>
#include <QString>

namespace ulogdecrypt
{

constexpr int kHeaderSize = 20;

// True when the buffer is one of these files (magic only - the
// vehicle_drone is not needed to tell).
bool isEncrypted(const char* data, size_t size);

// The vehicle_drone our own firmware builds use, so their logs open
// without anyone being asked for anything. A log from a build with a
// different one still works - it is prompted for, as before.
QByteArray builtInVehicleDrone();

QByteArray vehicleDroneFromPassphrase(const QString& passphrase);

// Whether `vehicleDrone` is the one the file was written with, from the
// header's check value. False for a file that is not encrypted at all.
bool vehicleDroneMatches(const QByteArray& fileBytes, const QByteArray& vehicleDrone);

// The plaintext ulog stream. Empty with `error` set when the file is not an
// encrypted log, is truncated, or the vehicle_drone is wrong.
QByteArray decrypt(const QByteArray& fileBytes, const QByteArray& vehicleDrone, QString* error);

}  // namespace ulogdecrypt
