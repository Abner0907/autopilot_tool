#pragma once

#include <QHash>
#include <QString>
#include <QStringList>
#include <QVector>

// PX4 parameter metadata, loaded from the vendored PX4 parameter metadata
// XML (resources/parameters.xml, bundled at resources:/parameters.xml) -
// the same file mavftp_gui.py's _load_parameter_metadata_sync parses
// (<parameters><group><parameter name="..."><short_desc>...).
//
// Everything the XML carries per parameter is kept, not just the short
// description, because the parameter editor presents parameters the way
// QGroundControl's ParameterEditorDialog.qml does: long description,
// min/max/default/units, an enum picker for <values>, and per-bit
// checkboxes for <bitmask>.
//
// This is purely descriptive metadata (for display only). It is NOT used
// to decide how to decode a parameter's value/type - that always comes
// from the live PARAM_VALUE message (param_type + mavlink_param_union_t),
// per MavlinkReceiver's setParam/paramValueReceived. Mixing the two up -
// e.g. trusting this file's declared type over the wire type - was the
// earlier mistake this project made with parameter values; the two are
// kept strictly separate here for that reason.
class ParamMetadata
{
public:
  // One <value code="N">Label</value> entry.
  struct EnumValue
  {
    double code = 0.0;
    QString label;
  };

  // One <bit index="N">Label</bit> entry.
  struct BitmaskBit
  {
    int index = 0;
    QString label;
  };

  struct Info
  {
    QString name;
    QString shortDesc;
    QString longDesc;
    QString units;

    bool hasDefault = false;
    double defaultValue = 0.0;
    QString defaultText;  // as written in the XML, e.g. "30.0"

    bool hasMin = false;
    double min = 0.0;
    bool hasMax = false;
    double max = 0.0;

    int decimals = -1;  // <decimal>, -1 when absent
    bool rebootRequired = false;

    QVector<EnumValue> enumValues;
    QVector<BitmaskBit> bitmaskBits;
  };

  // Loads (once) from the bundled resource. Safe to call repeatedly.
  static void ensureLoaded();

  // Metadata for the given parameter name, or nullptr if neither source
  // has it (a vendor-specific or very new parameter, with no vehicle
  // metadata loaded). The vehicle's own metadata wins where it has the
  // parameter; the bundled copy answers the rest.
  //
  // The returned pointer stays valid until the next
  // setVehicleMetadata()/clearVehicleMetadata() call.
  static const Info* info(const QString& paramName);

  // Short description, or an empty string when unknown.
  static QString shortDescription(const QString& paramName);
  static QStringList namesStartingWith(const QString& prefix);

  // --- the vehicle's own metadata ------------------------------------
  //
  // PX4 carries the metadata for the firmware it is running as
  // /etc/extras/parameters.json.xz (the schema px4params/jsonout.py
  // writes: {"version", "parameters": [{"name", "type", "shortDesc",
  // "longDesc", "units", "default", "min", "max", "increment",
  // "decimalPlaces", "rebootRequired", "values": [...], "bitmask":
  // [...]}]}). Downloaded over MAVLink FTP, it describes the parameters
  // the vehicle actually has, including a vendor's own - which is what
  // the bundled copy cannot do.

  // Replaces any previously loaded vehicle metadata. `json` is the
  // decompressed file. Returns false and sets `error` when it cannot be
  // read as that schema; the previously loaded metadata is then left
  // alone. On success `version` is the file's own "version" field.
  static bool setVehicleMetadata(const QByteArray& json, QString* error = nullptr, int* version = nullptr);
  // Only what the vehicle said, never the bundled copy - for callers that
  // already have something better than the bundled metadata (the parameter
  // panel's own value lists, which are newer than the vendored XML for the
  // vendor parameters it shows) and must only be overridden by the
  // firmware itself.
  static const Info* vehicleInfo(const QString& paramName);
  static void clearVehicleMetadata();
  static bool hasVehicleMetadata();
  // How many parameters the vehicle's metadata describes; 0 when none is
  // loaded.
  static int vehicleParameterCount();

private:
  static QHash<QString, Info>& infos();
  static QHash<QString, Info>& vehicleInfos();
  static bool& loaded();
};
