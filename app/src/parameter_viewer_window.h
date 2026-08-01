#pragma once

#include <QWidget>
#include <QMap>

#include "mavlink_receiver.h"

class QTableWidget;
class QLineEdit;
class QLabel;
class QPushButton;
class QProgressBar;

// Read-only viewer for every parameter the vehicle reports: name, value,
// type, and (where available) description. Modeled on mavftp_gui.py's
// "Parameter Viewer" (open_parameter_viewer/_load_parameters) and
// ParameterManager.cc in FlyDynamics3/QGC, which is the authority this
// project follows for *how* a parameter's value must be interpreted.
//
// Type handling: the value shown is always decoded from the live
// PARAM_VALUE's param_type via MavlinkReceiver's
// mavlink_param_union_t-based decode (see mavlink_receiver.cpp), the same
// path used elsewhere in this app - never inferred from the (separate,
// purely descriptive) vendored parameters.xml metadata. Getting these two
// mixed up previously produced wrong values; this window is careful to
// keep them apart.
class ParameterViewerWindow : public QWidget
{
  Q_OBJECT
public:
  explicit ParameterViewerWindow(MavlinkReceiver* receiver, QWidget* parent = nullptr);

private slots:
  void onRefreshClicked();
  void onParamListEntryReceived(const QString& paramId, double value, quint8 paramType, quint16 index,
                                 quint16 count);
  void onFilterTextChanged(const QString& text);

private:
  static QString typeName(quint8 paramType);
  static QString formatValue(double value, quint8 paramType);
  void applyFilter();

  MavlinkReceiver* _receiver;

  QLineEdit* _filterEdit;
  QPushButton* _refreshButton;
  QProgressBar* _progressBar;
  QLabel* _countLabel;
  QTableWidget* _table;

  QMap<QString, int> _rowForName;
  quint16 _expectedCount = 0;
  bool _hasExpectedCount = false;
};
