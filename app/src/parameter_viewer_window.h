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
  // Opens the QGC-style per-parameter dialog (read-only until edit mode is
  // unlocked); an accepted edit is sent as a PARAM_SET.
  void onCellActivated(int row, int column);

protected:
  // Counts clicks on the parameter-count label to unlock editing - see
  // kEditUnlockClicks.
  bool eventFilter(QObject* watched, QEvent* event) override;

private:
  static QString typeName(quint8 paramType);
  void applyFilter();
  void enableEditing();
  // Row holding paramId, or -1. Repairs _rowForName when a header-click
  // re-sort has moved rows out from under the cached indices.
  int rowForParam(const QString& paramId);

  MavlinkReceiver* _receiver;

  QLineEdit* _filterEdit;
  QPushButton* _refreshButton;
  QProgressBar* _progressBar;
  QLabel* _countLabel;
  QTableWidget* _table;

  QMap<QString, int> _rowForName;
  quint16 _expectedCount = 0;
  bool _hasExpectedCount = false;

  // Hidden edit mode: double-clicking a row always opens the parameter
  // dialog, but it can only write once the count label has been clicked
  // kEditUnlockClicks times. A saved edit is sent as a PARAM_SET and the
  // vehicle's PARAM_VALUE echo writes the confirmed value back.
  static constexpr int kEditUnlockClicks = 10;
  int _countLabelClicks = 0;
  bool _editingEnabled = false;
};
