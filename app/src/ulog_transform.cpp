#include "ulog_transform.h"

#include <QComboBox>
#include <QStackedWidget>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QCheckBox>
#include <QFormLayout>
#include <QVBoxLayout>
#include <QLabel>
#include <QDialogButtonBox>
#include <algorithm>
#include <cmath>
#include <limits>

QString ULogTransformSpec::typeName(Type t)
{
  switch (t)
  {
    case None: return "None (raw data)";
    case FirstDerivative: return "First Derivative";
    case Integral: return "Integral";
    case MovingAverage: return "Moving Average";
    case MovingRMS: return "Moving RMS";
    case MovingVariance: return "Moving Variance";
    case ScaleOffset: return "Scale / Offset";
    case Absolute: return "Absolute Value";
    case OutlierRemoval: return "Outlier Removal";
  }
  return "None (raw data)";
}

QStringList ULogTransformSpec::allTypeNames()
{
  QStringList names;
  for (int t = None; t <= OutlierRemoval; ++t)
  {
    names.append(typeName(static_cast<Type>(t)));
  }
  return names;
}

namespace
{
// Recomputes the cached bounds after a filter has changed the samples.
void finalize(ULogCurveData& d)
{
  if (d.x.empty())
  {
    d.xMin = d.xMax = 0.0;
    d.yMin = 0.0;
    d.yMax = 1.0;
    return;
  }
  double lo = std::numeric_limits<double>::max();
  double hi = std::numeric_limits<double>::lowest();
  for (double v : d.y)
  {
    if (std::isfinite(v))
    {
      lo = std::min(lo, v);
      hi = std::max(hi, v);
    }
  }
  if (lo > hi)
  {
    lo = 0.0;
    hi = 1.0;
  }
  d.xMin = d.x.front();
  d.xMax = d.x.back();
  d.yMin = lo;
  d.yMax = hi;
}
}  // namespace

std::shared_ptr<const ULogCurveData> applyULogTransform(const ULogCurveData& src, const ULogTransformSpec& spec)
{
  auto out = std::make_shared<ULogCurveData>();
  const size_t n = src.x.size();
  if (n == 0)
  {
    finalize(*out);
    return out;
  }

  switch (spec.type)
  {
    case ULogTransformSpec::None:
    {
      *out = src;
      return out;
    }

    // (y[i]-y[i-1])/dt, timestamped at the *previous* sample - matching
    // FirstDerivative::calculateNextPoint.
    case ULogTransformSpec::FirstDerivative:
    {
      out->x.reserve(n);
      out->y.reserve(n);
      for (size_t i = 1; i < n; ++i)
      {
        const double dt = (spec.dt == 0.0) ? (src.x[i] - src.x[i - 1]) : spec.dt;
        if (dt <= 0.0)
        {
          continue;
        }
        out->x.push_back(src.x[i - 1]);
        out->y.push_back((src.y[i] - src.y[i - 1]) / dt);
      }
      break;
    }

    // Trapezoidal accumulation, timestamped at the current sample.
    case ULogTransformSpec::Integral:
    {
      out->x.reserve(n);
      out->y.reserve(n);
      double acc = 0.0;
      for (size_t i = 1; i < n; ++i)
      {
        const double dt = (spec.dt == 0.0) ? (src.x[i] - src.x[i - 1]) : spec.dt;
        if (dt <= 0.0)
        {
          continue;
        }
        acc += (src.y[i] + src.y[i - 1]) * dt / 2.0;
        out->x.push_back(src.x[i]);
        out->y.push_back(acc);
      }
      break;
    }

    // Sliding window of `samples`. PlotJuggler pre-fills the ring buffer
    // with the first sample, so early output is defined rather than
    // ramping up from a partial window - a running sum reproduces that
    // without the O(n*window) cost.
    case ULogTransformSpec::MovingAverage:
    {
      const size_t win = std::max<size_t>(1, std::min<size_t>(spec.samples, n));
      out->x.reserve(n);
      out->y.reserve(n);
      double sum = src.y[0] * static_cast<double>(win);
      for (size_t i = 0; i < n; ++i)
      {
        const double entering = src.y[i];
        const double leaving = (i >= win) ? src.y[i - win] : src.y[0];
        sum += entering - leaving;

        double t = src.x[i];
        if (spec.timeOffset)
        {
          const size_t firstIdx = (i >= win - 1) ? (i - (win - 1)) : 0;
          t = (src.x[i] + src.x[firstIdx]) / 2.0;
        }
        out->x.push_back(t);
        out->y.push_back(sum / static_cast<double>(win));
      }
      break;
    }

    case ULogTransformSpec::MovingRMS:
    {
      const size_t win = std::max<size_t>(1, std::min<size_t>(spec.samples, n));
      out->x.reserve(n);
      out->y.reserve(n);
      double sumSq = src.y[0] * src.y[0] * static_cast<double>(win);
      for (size_t i = 0; i < n; ++i)
      {
        const double entering = src.y[i];
        const double leaving = (i >= win) ? src.y[i - win] : src.y[0];
        sumSq += entering * entering - leaving * leaving;
        out->x.push_back(src.x[i]);
        out->y.push_back(std::sqrt(std::max(0.0, sumSq / static_cast<double>(win))));
      }
      break;
    }

    // Population variance over the window: E[y^2] - E[y]^2.
    case ULogTransformSpec::MovingVariance:
    {
      const size_t win = std::max<size_t>(1, std::min<size_t>(spec.samples, n));
      out->x.reserve(n);
      out->y.reserve(n);
      double sum = src.y[0] * static_cast<double>(win);
      double sumSq = src.y[0] * src.y[0] * static_cast<double>(win);
      for (size_t i = 0; i < n; ++i)
      {
        const double entering = src.y[i];
        const double leaving = (i >= win) ? src.y[i - win] : src.y[0];
        sum += entering - leaving;
        sumSq += entering * entering - leaving * leaving;
        const double N = static_cast<double>(win);
        const double mean = sum / N;
        out->x.push_back(src.x[i]);
        out->y.push_back(std::max(0.0, sumSq / N - mean * mean));
      }
      break;
    }

    case ULogTransformSpec::ScaleOffset:
    {
      out->x.reserve(n);
      out->y.reserve(n);
      for (size_t i = 0; i < n; ++i)
      {
        out->x.push_back(src.x[i] + spec.timeShift);
        out->y.push_back(spec.scale * src.y[i] + spec.valueOffset);
      }
      break;
    }

    case ULogTransformSpec::Absolute:
    {
      out->x.reserve(n);
      out->y.reserve(n);
      for (size_t i = 0; i < n; ++i)
      {
        out->x.push_back(src.x[i]);
        out->y.push_back(std::abs(src.y[i]));
      }
      break;
    }

    // Drops single-sample spikes: a direction reversal whose jump is more
    // than `threshold` times the preceding step - OutlierRemovalFilter.
    case ULogTransformSpec::OutlierRemoval:
    {
      out->x.reserve(n);
      out->y.reserve(n);

      // NB: not named `emit` - that is a Qt keyword macro.
      auto emitPoint = [&](size_t i) {
        out->x.push_back(src.x[i]);
        out->y.push_back(src.y[i]);
      };

      // The test at step i judges sample i-1: d1*d2 < 0 means i-1 is a
      // local reversal, and it is dropped when that reversal is more than
      // `threshold` times the preceding step. Matches
      // OutlierRemovalFilter, whose ring buffer likewise looks one sample
      // back before emitting.
      //
      // Note |d0| == 0 (a perfectly flat run before the spike) divides to
      // +inf, which compares greater than any threshold and so drops -
      // that is the original's behaviour too, and guarding it away would
      // miss spikes on constant signals entirely.
      for (size_t i = 0; i < n && i < 2; ++i)
      {
        emitPoint(i);
      }
      for (size_t i = 3; i < n; ++i)
      {
        const double d0 = src.y[i - 3] - src.y[i - 2];
        const double d1 = src.y[i - 2] - src.y[i - 1];
        const double d2 = src.y[i - 1] - src.y[i];
        if (d1 * d2 < 0.0)
        {
          const double jump = std::max(std::abs(d1), std::abs(d2));
          if (jump / std::abs(d0) > spec.threshold)
          {
            continue;  // drop sample i-1
          }
        }
        emitPoint(i - 1);
      }
      if (n >= 3)
      {
        emitPoint(n - 1);
      }
      break;
    }
  }

  finalize(*out);
  return out;
}

// ---------------------------------------------------------------------
// ULogTransformDialog
// ---------------------------------------------------------------------

ULogTransformDialog::ULogTransformDialog(const QStringList& curveNames, const QString& initialCurve,
                                          const ULogTransformSpec& initialSpec, QWidget* parent)
  : QDialog(parent)
{
  setWindowTitle("Apply filter to data");
  auto* layout = new QVBoxLayout(this);

  auto* form = new QFormLayout;
  _curveCombo = new QComboBox(this);
  _curveCombo->addItems(curveNames);
  if (!initialCurve.isEmpty())
  {
    const int idx = _curveCombo->findText(initialCurve);
    if (idx >= 0)
    {
      _curveCombo->setCurrentIndex(idx);
    }
  }
  form->addRow("Curve:", _curveCombo);

  _typeCombo = new QComboBox(this);
  _typeCombo->addItems(ULogTransformSpec::allTypeNames());
  _typeCombo->setCurrentIndex(static_cast<int>(initialSpec.type));
  form->addRow("Filter:", _typeCombo);
  layout->addLayout(form);

  // One page of parameters per filter, indexed to match the enum so the
  // type combo can drive the stack directly.
  _paramStack = new QStackedWidget(this);

  _paramStack->addWidget(new QLabel("Shows the unfiltered data.", this));  // None

  {
    auto* page = new QWidget(this);
    auto* f = new QFormLayout(page);
    _dtSpin = new QDoubleSpinBox(page);
    _dtSpin->setDecimals(6);
    _dtSpin->setRange(0.0, 1e6);
    _dtSpin->setValue(initialSpec.dt);
    _dtSpin->setToolTip("0 = use the actual time between samples");
    f->addRow("Fixed dt (0 = auto):", _dtSpin);
    _paramStack->addWidget(page);
  }
  {
    auto* page = new QWidget(this);
    auto* f = new QFormLayout(page);
    _dtIntegralSpin = new QDoubleSpinBox(page);
    _dtIntegralSpin->setDecimals(6);
    _dtIntegralSpin->setRange(0.0, 1e6);
    _dtIntegralSpin->setValue(initialSpec.dt);
    _dtIntegralSpin->setToolTip("0 = use the actual time between samples");
    f->addRow("Fixed dt (0 = auto):", _dtIntegralSpin);
    _paramStack->addWidget(page);
  }
  {
    auto* page = new QWidget(this);
    auto* f = new QFormLayout(page);
    _avgSamples = new QSpinBox(page);
    _avgSamples->setRange(1, 1000000);
    _avgSamples->setValue(initialSpec.samples);
    f->addRow("Window (samples):", _avgSamples);
    _avgTimeOffset = new QCheckBox("Timestamp at window midpoint", page);
    _avgTimeOffset->setChecked(initialSpec.timeOffset);
    f->addRow("", _avgTimeOffset);
    _paramStack->addWidget(page);
  }
  {
    auto* page = new QWidget(this);
    auto* f = new QFormLayout(page);
    _rmsSamples = new QSpinBox(page);
    _rmsSamples->setRange(1, 1000000);
    _rmsSamples->setValue(initialSpec.samples);
    f->addRow("Window (samples):", _rmsSamples);
    _paramStack->addWidget(page);
  }
  {
    auto* page = new QWidget(this);
    auto* f = new QFormLayout(page);
    _varSamples = new QSpinBox(page);
    _varSamples->setRange(1, 1000000);
    _varSamples->setValue(initialSpec.samples);
    f->addRow("Window (samples):", _varSamples);
    _paramStack->addWidget(page);
  }
  {
    auto* page = new QWidget(this);
    auto* f = new QFormLayout(page);
    _scale = new QDoubleSpinBox(page);
    _scale->setDecimals(6);
    _scale->setRange(-1e9, 1e9);
    _scale->setValue(initialSpec.scale);
    _valueOffset = new QDoubleSpinBox(page);
    _valueOffset->setDecimals(6);
    _valueOffset->setRange(-1e12, 1e12);
    _valueOffset->setValue(initialSpec.valueOffset);
    _timeShift = new QDoubleSpinBox(page);
    _timeShift->setDecimals(6);
    _timeShift->setRange(-1e9, 1e9);
    _timeShift->setValue(initialSpec.timeShift);
    f->addRow("Value scale:", _scale);
    f->addRow("Value offset:", _valueOffset);
    f->addRow("Time shift (s):", _timeShift);
    _paramStack->addWidget(page);
  }
  _paramStack->addWidget(new QLabel("Plots |y| of the source curve.", this));  // Absolute
  {
    auto* page = new QWidget(this);
    auto* f = new QFormLayout(page);
    _threshold = new QDoubleSpinBox(page);
    _threshold->setDecimals(3);
    _threshold->setRange(0.001, 1e6);
    _threshold->setValue(initialSpec.threshold);
    f->addRow("Threshold factor:", _threshold);
    _paramStack->addWidget(page);
  }

  layout->addWidget(_paramStack);
  _paramStack->setCurrentIndex(_typeCombo->currentIndex());
  connect(_typeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), _paramStack,
          &QStackedWidget::setCurrentIndex);

  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
  connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  layout->addWidget(buttons);
}

QString ULogTransformDialog::selectedCurve() const
{
  return _curveCombo->currentText();
}

ULogTransformSpec ULogTransformDialog::spec() const
{
  ULogTransformSpec s;
  s.type = static_cast<ULogTransformSpec::Type>(_typeCombo->currentIndex());

  switch (s.type)
  {
    case ULogTransformSpec::FirstDerivative:
      s.dt = _dtSpin->value();
      break;
    case ULogTransformSpec::Integral:
      s.dt = _dtIntegralSpin->value();
      break;
    case ULogTransformSpec::MovingAverage:
      s.samples = _avgSamples->value();
      s.timeOffset = _avgTimeOffset->isChecked();
      break;
    case ULogTransformSpec::MovingRMS:
      s.samples = _rmsSamples->value();
      break;
    case ULogTransformSpec::MovingVariance:
      s.samples = _varSamples->value();
      break;
    case ULogTransformSpec::ScaleOffset:
      s.scale = _scale->value();
      s.valueOffset = _valueOffset->value();
      s.timeShift = _timeShift->value();
      break;
    case ULogTransformSpec::OutlierRemoval:
      s.threshold = _threshold->value();
      break;
    default:
      break;
  }
  return s;
}
