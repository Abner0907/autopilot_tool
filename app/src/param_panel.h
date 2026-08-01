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

// Lets the user view and set a small set of named MAVLink parameters on the
// connected vehicle via the parameter protocol
// (PARAM_REQUEST_READ/PARAM_SET/PARAM_VALUE). Each parameter is shown as an
// editable combo box: known enum values are offered as a dropdown, but any
// integer can also be typed in directly.
class ParamPanel : public QWidget
{
  Q_OBJECT
public:
  explicit ParamPanel(MavlinkReceiver* receiver, QWidget* parent = nullptr);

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
    QLabel* statusLabel = nullptr;
  };

  void addParamRow(const QString& name, quint8 defaultType, const QVector<EnumEntry>& enumValues);
  void requestParam(const QString& name);
  void setParamFromUi(const QString& name);

  MavlinkReceiver* _receiver;
  QVBoxLayout* _mainLayout;
  QMap<QString, ParamRow> _params;
};
