#pragma once

#include <QWidget>
#include <QString>
#include <QVector>
#include <QMap>

#include "mavlink_receiver.h"

class QComboBox;
class QLabel;
class QPushButton;
class QVBoxLayout;
class VehicleParamMetadata;

// Lets the user view and set a small set of named MAVLink parameters on the
// connected vehicle via the parameter protocol
// (PARAM_REQUEST_READ/PARAM_SET/PARAM_VALUE). Each parameter is shown as an
// editable combo box: known enum values are offered as a dropdown, but any
// integer can also be typed in directly.
//
// The value names and descriptions come from the vehicle's own parameter
// metadata once VehicleParamMetadata has downloaded it - these are
// vendor-specific parameters, so the firmware's own description of them is
// the only one that can be right. The lists passed to addParamRow() are
// what is shown until then (and if the vehicle does not carry metadata).
class ParamPanel : public QWidget
{
  Q_OBJECT
public:
  // `metadata` may be nullptr, in which case the built-in value lists are
  // the only ones used.
  explicit ParamPanel(MavlinkReceiver* receiver, VehicleParamMetadata* metadata = nullptr,
                      QWidget* parent = nullptr);

private slots:
  void onParamValueReceived(const QString& paramId, double value, quint8 paramType);

private:
  struct EnumEntry
  {
    int value;
    QString label;
  };

  struct ParamRow
  {
    QString name;
    quint8 defaultType;   // PX4's type for this param, used until we hear otherwise.
    quint8 lastType;
    bool hasKnownType = false;
    QComboBox* combo = nullptr;
    QLabel* nameLabel = nullptr;
    QLabel* statusLabel = nullptr;
    // The values this row was built with, kept so the vehicle's metadata
    // can replace them and a vehicle without metadata can get them back.
    QVector<EnumEntry> builtInValues;
  };

  void addParamRow(const QString& name, quint8 defaultType, const QVector<EnumEntry>& enumValues);
  void requestParam(const QString& name);
  void setParamFromUi(const QString& name);
  // Rebuilds every row's dropdown and tooltip from whatever metadata is
  // loaded now, keeping the value currently shown.
  void applyMetadata();
  void applyMetadataToRow(ParamRow& row);

  MavlinkReceiver* _receiver;
  VehicleParamMetadata* _metadata;
  QVBoxLayout* _mainLayout;
  QMap<QString, ParamRow> _params;
};
