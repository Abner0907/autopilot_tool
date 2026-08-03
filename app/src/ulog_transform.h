#pragma once

#include <QDialog>
#include <QString>
#include <QStringList>
#include <memory>

#include "ulog_transform_spec.h"
#include "ulog_plot_widget.h"

class QComboBox;
class QStackedWidget;
class QDoubleSpinBox;
class QSpinBox;
class QCheckBox;

// (ULogTransformSpec now lives in ulog_transform_spec.h.)

// Runs `spec` over `src`, returning the filtered curve. Returns a copy of
// the source when spec.type == None, and never returns null.
std::shared_ptr<const ULogCurveData> applyULogTransform(const ULogCurveData& src, const ULogTransformSpec& spec);

// The dialog behind "Apply filter to data...": pick one of the plot's
// curves, pick a filter, set its parameters. Modeled on PlotJuggler's
// DialogTransformEditor.
class ULogTransformDialog : public QDialog
{
  Q_OBJECT
public:
  ULogTransformDialog(const QStringList& curveNames, const QString& initialCurve,
                      const ULogTransformSpec& initialSpec, QWidget* parent = nullptr);

  QString selectedCurve() const;
  ULogTransformSpec spec() const;

private:
  QComboBox* _curveCombo;
  QComboBox* _typeCombo;
  QStackedWidget* _paramStack;

  QDoubleSpinBox* _dtSpin;          // derivative
  QDoubleSpinBox* _dtIntegralSpin;  // integral
  QSpinBox* _avgSamples;
  QCheckBox* _avgTimeOffset;
  QSpinBox* _rmsSamples;
  QSpinBox* _varSamples;
  QDoubleSpinBox* _scale;
  QDoubleSpinBox* _valueOffset;
  QDoubleSpinBox* _timeShift;
  QDoubleSpinBox* _threshold;
};
