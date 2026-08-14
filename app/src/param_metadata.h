#pragma once

#include <QHash>
#include <QString>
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

  // Metadata for the given parameter name, or nullptr if it is not in this
  // vendored copy (e.g. a vendor-specific or very new parameter). The
  // returned pointer stays valid for the process lifetime.
  static const Info* info(const QString& paramName);

  // Short description, or an empty string when unknown.
  static QString shortDescription(const QString& paramName);

private:
  static QHash<QString, Info>& infos();
  static bool& loaded();
};
