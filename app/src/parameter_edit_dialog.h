#pragma once

#include <QDialog>
#include <QVector>

#include "param_metadata.h"

class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;

// Single-parameter editor, a Qt Widgets port of QGroundControl's
// ParameterEditorDialog.qml (src/QmlControls) - same content and same
// order: the value editor (plain field, enum combo, or one checkbox per
// bitmask bit), short/long description, min/max/default, the
// "reboot required" note, and the in-flight warning. The "Manual Entry"
// escape hatch that lets an enum/bitmask parameter be typed as a raw
// number is kept too, since PX4 parameters occasionally hold values the
// metadata does not enumerate.
//
// Read-only mode (editable=false) mirrors QGC's _readOnlyDisplay path: the
// same information, a Close button, and no way to change anything - which
// is what the Parameter Viewer shows until its hidden edit mode is
// unlocked.
//
// Metadata (enum/bitmask/min/max/units) is display and validation only;
// the value is always encoded for the wire using the live PARAM_VALUE
// param_type passed to the constructor, never the XML's declared type.
class ParameterEditDialog : public QDialog
{
  Q_OBJECT
public:
  ParameterEditDialog(const QString& paramId, double value, quint8 paramType, bool editable,
                      QWidget* parent = nullptr);

  // The value to send, valid once the dialog was accepted.
  double newValue() const { return _newValue; }

  // QGC-style one-line rendering of a value for a parameter list: the enum
  // label, the comma-joined labels of the set bitmask bits, or the plain
  // value with its units - see ParameterEditor.qml's col1String().
  static QString displayValue(const QString& paramId, double value, quint8 paramType);
  // Plain numeric rendering, integer types without a fractional part.
  static QString formatNumber(double value, quint8 paramType);
  static bool isIntegerType(quint8 paramType);

private slots:
  void onAccept();

private:
  void buildUi();
  // Reflects the current editor (combo/bitmask/field) into the plain text
  // field, which is always the single source of truth on save.
  void updateFieldFromBitmask();
  void onManualEntryToggled(bool manual);

  QString _paramId;
  quint8 _paramType;
  bool _editable;
  double _initialValue;
  double _newValue;
  const ParamMetadata::Info* _meta;

  bool _showCombo = false;
  bool _showBitmask = false;

  QLineEdit* _valueField = nullptr;
  QComboBox* _enumCombo = nullptr;
  QCheckBox* _manualEntry = nullptr;
  QLabel* _validationLabel = nullptr;
  QVector<QCheckBox*> _bitChecks;
  class QWidget* _bitmaskGroup = nullptr;
};
