#pragma once

#include <QHash>
#include <QString>

// Short descriptions for PX4 parameters, loaded from the vendored PX4
// parameter metadata XML (resources/parameters.xml, bundled at
// resources:/parameters.xml) - matching mavftp_gui.py's
// _load_parameter_metadata_sync, which parses the same file format
// (<parameters><group><parameter name="..."><short_desc>...</short_desc>).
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
  // Loads (once) from the bundled resource. Safe to call repeatedly.
  static void ensureLoaded();

  // Short description for the given parameter name, or an empty string if
  // not found in the metadata (e.g. a vendor-specific or very new
  // parameter not present in this vendored copy).
  static QString shortDescription(const QString& paramName);

private:
  static QHash<QString, QString>& shortDescriptions();
  static bool& loaded();
};
