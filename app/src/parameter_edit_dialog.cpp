#include "parameter_edit_dialog.h"

#include "mavlink_receiver.h"  // MAV_PARAM_TYPE_*
#include "screen_scaling.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFrame>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QStringList>
#include <QVBoxLayout>
#include <QHBoxLayout>

#include <cmath>

namespace
{
// Wraps a long description so a 60-character-wide dialog does not grow to
// the width of the longest sentence in parameters.xml.
QLabel* wrappedLabel(const QString& text, QWidget* parent)
{
  auto* label = new QLabel(text, parent);
  label->setWordWrap(true);
  label->setTextInteractionFlags(Qt::TextSelectableByMouse);
  return label;
}
}  // namespace

bool ParameterEditDialog::isIntegerType(quint8 paramType)
{
  switch (paramType)
  {
    case MAV_PARAM_TYPE_UINT8:
    case MAV_PARAM_TYPE_INT8:
    case MAV_PARAM_TYPE_UINT16:
    case MAV_PARAM_TYPE_INT16:
    case MAV_PARAM_TYPE_UINT32:
    case MAV_PARAM_TYPE_INT32:
    case MAV_PARAM_TYPE_UINT64:
    case MAV_PARAM_TYPE_INT64:
      return true;
    default:
      return false;
  }
}

QString ParameterEditDialog::formatNumber(double value, quint8 paramType)
{
  if (isIntegerType(paramType))
  {
    return QString::number(static_cast<qint64>(value));
  }
  return QString::number(value, 'g', 6);
}

QString ParameterEditDialog::displayValue(const QString& paramId, double value, quint8 paramType)
{
  const QString number = formatNumber(value, paramType);
  const ParamMetadata::Info* meta = ParamMetadata::info(paramId);
  if (!meta)
  {
    return number;
  }

  if (!meta->bitmaskBits.isEmpty())
  {
    const auto bits = static_cast<quint64>(value);
    QStringList set;
    for (const ParamMetadata::BitmaskBit& bit : meta->bitmaskBits)
    {
      if (bits & (1ULL << bit.index))
      {
        set.append(bit.label);
      }
    }
    return set.isEmpty() ? QString("%1 (none)").arg(number) : QString("%1 (%2)").arg(number, set.join(", "));
  }

  for (const ParamMetadata::EnumValue& entry : meta->enumValues)
  {
    if (qFuzzyCompare(entry.code + 1.0, value + 1.0))
    {
      return QString("%1 (%2)").arg(number, entry.label);
    }
  }

  return meta->units.isEmpty() ? number : QString("%1 %2").arg(number, meta->units);
}

ParameterEditDialog::ParameterEditDialog(const QString& paramId, double value, quint8 paramType, bool editable,
                                          QWidget* parent)
  : QDialog(parent)
  , _paramId(paramId)
  , _paramType(paramType)
  , _editable(editable)
  , _initialValue(value)
  , _newValue(value)
  , _meta(ParamMetadata::info(paramId))
{
  setWindowTitle(paramId);
  buildUi();
}

void ParameterEditDialog::buildUi()
{
  // An enum picker is only offered when the parameter is not a bitmask -
  // same rule as QGC's _showCombo.
  _showBitmask = _meta && !_meta->bitmaskBits.isEmpty();
  _showCombo = _meta && !_meta->enumValues.isEmpty() && !_showBitmask;

  auto* outerLayout = new QVBoxLayout(this);

  auto* scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  auto* content = new QWidget(scroll);
  auto* layout = new QVBoxLayout(content);
  scroll->setWidget(content);
  outerLayout->addWidget(scroll, /*stretch=*/1);

  auto* header = wrappedLabel(_paramId, content);
  QFont headerFont = header->font();
  headerFont.setBold(true);
  header->setFont(headerFont);
  layout->addWidget(header);

  _validationLabel = wrappedLabel(QString(), content);
  _validationLabel->setStyleSheet("color: #c92b2b;");
  _validationLabel->setVisible(false);
  layout->addWidget(_validationLabel);

  // --- value editor --------------------------------------------------
  auto* editRow = new QHBoxLayout;
  editRow->addWidget(new QLabel("Value:", content));

  _valueField = new QLineEdit(formatNumber(_initialValue, _paramType), content);
  _valueField->setMinimumWidth(ScreenScaling::scaled(160));
  _valueField->setReadOnly(!_editable);
  editRow->addWidget(_valueField);

  if (_meta && !_meta->units.isEmpty())
  {
    editRow->addWidget(new QLabel(_meta->units, content));
  }

  if (_showCombo)
  {
    _enumCombo = new QComboBox(content);
    for (const ParamMetadata::EnumValue& entry : _meta->enumValues)
    {
      _enumCombo->addItem(QString("%1 - %2").arg(formatNumber(entry.code, _paramType), entry.label), entry.code);
    }
    // A value the metadata does not enumerate must not be silently snapped
    // to the first entry, so leave the combo unselected in that case and
    // let the plain field carry it.
    const int index = _enumCombo->findData(_initialValue);
    _enumCombo->setCurrentIndex(index);
    _enumCombo->setEnabled(_editable);
    connect(_enumCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
      if (idx >= 0)
      {
        _valueField->setText(formatNumber(_enumCombo->itemData(idx).toDouble(), _paramType));
      }
    });
    editRow->addWidget(_enumCombo, /*stretch=*/1);
    // The raw field is redundant while the combo drives the value; QGC
    // hides it unless "Manual Entry" is checked.
    _valueField->setVisible(false);
  }

  editRow->addStretch();

  if (_editable && _meta && _meta->hasDefault)
  {
    auto* resetButton = new QPushButton("Reset To Default", content);
    connect(resetButton, &QPushButton::clicked, this, [this]() {
      _valueField->setText(formatNumber(_meta->defaultValue, _paramType));
      if (_enumCombo)
      {
        _enumCombo->setCurrentIndex(_enumCombo->findData(_meta->defaultValue));
      }
      if (_showBitmask)
      {
        const auto bits = static_cast<quint64>(_meta->defaultValue);
        for (int i = 0; i < _bitChecks.size(); ++i)
        {
          QSignalBlocker blocker(_bitChecks[i]);
          _bitChecks[i]->setChecked((bits & (1ULL << _meta->bitmaskBits[i].index)) != 0);
        }
      }
    });
    editRow->addWidget(resetButton);
  }
  layout->addLayout(editRow);

  // --- bitmask bits ---------------------------------------------------
  if (_showBitmask)
  {
    auto* bitsBox = new QGroupBox("Bits", content);
    auto* bitsLayout = new QVBoxLayout(bitsBox);
    const auto bits = static_cast<quint64>(_initialValue);
    for (const ParamMetadata::BitmaskBit& bit : _meta->bitmaskBits)
    {
      auto* check = new QCheckBox(QString("%1: %2").arg(bit.index).arg(bit.label), bitsBox);
      check->setChecked((bits & (1ULL << bit.index)) != 0);
      check->setEnabled(_editable);
      connect(check, &QCheckBox::toggled, this, [this]() { updateFieldFromBitmask(); });
      bitsLayout->addWidget(check);
      _bitChecks.append(check);
    }
    _bitmaskGroup = bitsBox;
    layout->addWidget(bitsBox);
    _valueField->setVisible(false);
  }

  // --- descriptions ---------------------------------------------------
  if (_meta && !_meta->shortDesc.isEmpty())
  {
    layout->addWidget(wrappedLabel(_meta->shortDesc, content));
  }
  if (_meta && !_meta->longDesc.isEmpty())
  {
    auto* longLabel = wrappedLabel(_meta->longDesc, content);
    longLabel->setStyleSheet("color: palette(mid);");
    layout->addWidget(longLabel);
  }
  if (!_meta)
  {
    layout->addWidget(wrappedLabel("No metadata for this parameter in the bundled PX4 parameter list.", content));
  }

  // --- min / max / default --------------------------------------------
  QStringList limits;
  if (_meta && _meta->hasMin)
  {
    limits.append(QString("Min: %1").arg(formatNumber(_meta->min, _paramType)));
  }
  if (_meta && _meta->hasMax)
  {
    limits.append(QString("Max: %1").arg(formatNumber(_meta->max, _paramType)));
  }
  if (_meta && _meta->hasDefault)
  {
    limits.append(QString("Default: %1").arg(_meta->defaultText));
  }
  if (!limits.isEmpty())
  {
    layout->addWidget(new QLabel(limits.join("    "), content));
  }

  if (_meta && _meta->rebootRequired)
  {
    auto* rebootLabel = wrappedLabel("Vehicle reboot required after change", content);
    rebootLabel->setStyleSheet("color: #e6c200;");
    layout->addWidget(rebootLabel);
  }

  if (_editable)
  {
    auto* warning = wrappedLabel("Warning: Modifying values while the vehicle is in flight can lead to vehicle "
                                  "instability and possible vehicle loss. Make sure you know what you are doing "
                                  "and double-check your values before saving.",
                                  content);
    warning->setStyleSheet("color: #c92b2b;");
    layout->addWidget(warning);
  }

  // "Manual Entry" lets a value outside the metadata's enum/bitmask be
  // typed in - QGC keeps the same escape hatch.
  if (_editable && (_showCombo || _showBitmask))
  {
    _manualEntry = new QCheckBox("Manual entry", content);
    connect(_manualEntry, &QCheckBox::toggled, this, &ParameterEditDialog::onManualEntryToggled);
    layout->addWidget(_manualEntry);

    // A value none of the entries cover can only be represented by the raw
    // field, so start there rather than showing a misleading picker.
    if (_showCombo && _enumCombo->currentIndex() < 0)
    {
      _manualEntry->setChecked(true);
    }
  }

  layout->addStretch();

  auto* buttons =
      new QDialogButtonBox(_editable ? (QDialogButtonBox::Save | QDialogButtonBox::Cancel) : QDialogButtonBox::Close,
                            this);
  connect(buttons, &QDialogButtonBox::accepted, this, &ParameterEditDialog::onAccept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  outerLayout->addWidget(buttons);

  ScreenScaling::applyPreferredSize(this, 560, 520);
}

void ParameterEditDialog::updateFieldFromBitmask()
{
  quint64 bits = 0;
  for (int i = 0; i < _bitChecks.size(); ++i)
  {
    if (_bitChecks[i]->isChecked())
    {
      bits |= (1ULL << _meta->bitmaskBits[i].index);
    }
  }
  _valueField->setText(QString::number(bits));
}

void ParameterEditDialog::onManualEntryToggled(bool manual)
{
  _valueField->setVisible(manual);
  if (_enumCombo)
  {
    _enumCombo->setVisible(!manual);
  }
  if (_bitmaskGroup)
  {
    _bitmaskGroup->setEnabled(!manual);
  }
  if (manual)
  {
    _valueField->setFocus();
  }
}

void ParameterEditDialog::onAccept()
{
  const QString text = _valueField->text().trimmed();

  bool ok = false;
  double value = 0.0;
  if (isIntegerType(_paramType))
  {
    value = static_cast<double>(text.toLongLong(&ok));
    if (!ok)
    {
      // Tolerate "3.0" for an integer parameter as long as it really is a
      // whole number - typing a decimal point is an easy slip.
      const double asDouble = text.toDouble(&ok);
      ok = ok && std::floor(asDouble) == asDouble;
      value = asDouble;
    }
  }
  else
  {
    value = text.toDouble(&ok);
  }

  const auto fail = [this](const QString& message) {
    _validationLabel->setText(message);
    _validationLabel->setVisible(true);
  };

  if (!ok)
  {
    fail(QString("\"%1\" is not a valid value for this parameter.").arg(text));
    return;
  }
  // Range checks come from the metadata, so they can only be applied when
  // the metadata actually declares a bound.
  if (_meta && _meta->hasMin && value < _meta->min)
  {
    fail(QString("Value must be at least %1.").arg(formatNumber(_meta->min, _paramType)));
    return;
  }
  if (_meta && _meta->hasMax && value > _meta->max)
  {
    fail(QString("Value must be at most %1.").arg(formatNumber(_meta->max, _paramType)));
    return;
  }

  _newValue = value;
  accept();
}
