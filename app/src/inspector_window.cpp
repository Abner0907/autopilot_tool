#include "inspector_window.h"

#include <QComboBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSplitter>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

namespace
{
constexpr int kSampleIntervalMs = 200;

QString fieldKey(quint32 msgid, const QString& fieldName)
{
  return QString("%1|%2").arg(msgid).arg(fieldName);
}
}  // namespace

InspectorWindow::InspectorWindow(MavlinkInspector* inspector, QWidget* parent)
  : QWidget(parent), _inspector(inspector)
{
  setWindowTitle("MAVLink Inspector");
  setWindowFlag(Qt::Window);
  resize(1100, 650);

  auto* mainLayout = new QHBoxLayout(this);
  mainLayout->setContentsMargins(0, 0, 0, 0);

  // A splitter (rather than plain stretch factors) so the user can drag to
  // resize each panel - the plot column defaults much wider than the two
  // list panels, but isn't locked to that.
  auto* splitter = new QSplitter(Qt::Horizontal, this);
  mainLayout->addWidget(splitter);

  auto* leftPane = new QWidget(splitter);
  auto* leftColumn = new QVBoxLayout(leftPane);
  leftColumn->addWidget(new QLabel("Messages (name / rate Hz):", leftPane));
  _messageList = new QListWidget(leftPane);
  leftColumn->addWidget(_messageList);
  _rateLabel = new QLabel("Select a message to see its fields.", leftPane);
  leftColumn->addWidget(_rateLabel);
  splitter->addWidget(leftPane);

  auto* middlePane = new QWidget(splitter);
  auto* middleColumn = new QVBoxLayout(middlePane);
  middleColumn->addWidget(new QLabel("Fields (check to plot):", middlePane));
  _fieldTable = new QTableWidget(0, 3, middlePane);
  _fieldTable->setHorizontalHeaderLabels({ "Field", "Value", "Target Plot" });
  _fieldTable->horizontalHeader()->setStretchLastSection(false);
  _fieldTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  _fieldTable->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Fixed);
  _fieldTable->horizontalHeader()->resizeSection(2, 110);
  _fieldTable->verticalHeader()->setVisible(false);
  _fieldTable->verticalHeader()->setDefaultSectionSize(30);
  _fieldTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
  middleColumn->addWidget(_fieldTable);
  splitter->addWidget(middlePane);

  // Right pane: a stack of independent plot panels, each with its own
  // remove button, plus a prominent "+ Add Plot" pinned at the top (easy
  // to find, rather than buried below a possibly-tall stack of plots) -
  // lets fields with different units/scales be grouped onto separate
  // plots instead of sharing one.
  auto* rightPane = new QWidget(splitter);
  auto* rightOuter = new QVBoxLayout(rightPane);
  auto* addPlotButton = new QPushButton("+ Add Plot", rightPane);
  addPlotButton->setStyleSheet(
      "QPushButton { background-color: #1565c0; color: white; font-weight: bold; font-size: 13px; "
      "padding: 8px 14px; border-radius: 4px; }"
      "QPushButton:hover { background-color: #1e88e5; }");
  connect(addPlotButton, &QPushButton::clicked, this, &InspectorWindow::addPlot);
  rightOuter->addWidget(addPlotButton);
  _plotsColumn = new QVBoxLayout;
  rightOuter->addLayout(_plotsColumn, /*stretch=*/1);
  splitter->addWidget(rightPane);

  // Message/field lists start narrow (half their original width), plot
  // column gets the rest - matches the window's default 1100px width
  // (110 + 130 + 860).
  splitter->setSizes({ 110, 180, 810 });

  addPlot();

  connect(_messageList, &QListWidget::currentItemChanged, this, &InspectorWindow::onMessageSelectionChanged);
  connect(_inspector, &MavlinkInspector::newMessageSeen, this, &InspectorWindow::refreshMessageList);
  connect(_inspector, &MavlinkInspector::ratesUpdated, this, &InspectorWindow::refreshRatesDisplay);

  auto* sampleTimer = new QTimer(this);
  connect(sampleTimer, &QTimer::timeout, this, [this]() {
    refreshFieldTable();
    sampleCheckedFields();
  });
  sampleTimer->start(kSampleIntervalMs);

  refreshMessageList();
}

void InspectorWindow::addPlot()
{
  auto* container = new QWidget(this);
  auto* layout = new QVBoxLayout(container);
  layout->setContentsMargins(0, 4, 0, 4);

  auto* header = new QHBoxLayout;
  auto* titleLabel = new QLabel(QString("Plot %1").arg(_plots.size() + 1), container);
  header->addWidget(titleLabel);
  header->addStretch();
  auto* removeButton = new QPushButton("Remove", container);
  header->addWidget(removeButton);
  layout->addLayout(header);

  auto* plot = new PlotWidget(container);
  layout->addWidget(plot);

  _plotsColumn->addWidget(container);
  _plots.append(plot);
  _plotContainers.append(container);

  connect(removeButton, &QPushButton::clicked, this, [this, container]() {
    removePlot(_plotContainers.indexOf(container));
  });

  refreshPlotCombos();
}

void InspectorWindow::removePlot(int plotIndex)
{
  if (plotIndex < 0 || plotIndex >= _plots.size() || _plots.size() <= 1)
  {
    return;  // always keep at least one plot
  }

  // Anything routed to this plot loses its checkbox; anything routed to a
  // later plot shifts its index down by one.
  for (auto it = _plottedFields.begin(); it != _plottedFields.end();)
  {
    if (it->plotIndex == plotIndex)
    {
      it = _plottedFields.erase(it);
    }
    else
    {
      if (it->plotIndex > plotIndex)
      {
        --it->plotIndex;
      }
      ++it;
    }
  }

  delete _plotContainers.takeAt(plotIndex);
  _plots.removeAt(plotIndex);

  for (int i = 0; i < _plotContainers.size(); ++i)
  {
    auto* titleLabel = _plotContainers[i]->findChild<QLabel*>();
    if (titleLabel)
    {
      titleLabel->setText(QString("Plot %1").arg(i + 1));
    }
  }

  refreshFieldTable();
  refreshPlotCombos();
}

void InspectorWindow::refreshPlotCombos()
{
  for (int row = 0; row < _fieldTable->rowCount(); ++row)
  {
    auto* combo = qobject_cast<QComboBox*>(_fieldTable->cellWidget(row, 2));
    if (!combo)
    {
      continue;
    }
    const int previousIndex = combo->currentIndex();
    const QSignalBlocker blocker(combo);
    combo->clear();
    for (int i = 0; i < _plots.size(); ++i)
    {
      combo->addItem(QString("Plot %1").arg(i + 1));
    }
    combo->setCurrentIndex(qBound(0, previousIndex, _plots.size() - 1));
  }
}

QString InspectorWindow::selectedLabel() const
{
  QListWidgetItem* item = _messageList->currentItem();
  return item ? item->data(Qt::UserRole).toString() : QString();
}

QString InspectorWindow::seriesDisplayName(quint32 msgid, const QString& fieldName) const
{
  return QString("msg%1.%2").arg(msgid).arg(fieldName);
}

void InspectorWindow::refreshMessageList()
{
  const QString previouslySelected = selectedLabel();

  const QSignalBlocker blocker(_messageList);
  _messageList->clear();
  for (const QString& label : _inspector->messageLabels())
  {
    auto* item = new QListWidgetItem(label, _messageList);
    item->setData(Qt::UserRole, label);
    if (label == previouslySelected)
    {
      _messageList->setCurrentItem(item);
    }
  }

  refreshRatesDisplay();
}

void InspectorWindow::refreshRatesDisplay()
{
  for (int i = 0; i < _messageList->count(); ++i)
  {
    QListWidgetItem* item = _messageList->item(i);
    const QString label = item->data(Qt::UserRole).toString();
    const quint32 msgid = _inspector->msgidForLabel(label);
    item->setText(QString("%1  -  %2 Hz").arg(label).arg(_inspector->rateHz(msgid), 0, 'f', 1));
  }

  if (_messageList->currentItem())
  {
    const quint32 msgid = _inspector->msgidForLabel(selectedLabel());
    _rateLabel->setText(QString("Rate: %1 Hz").arg(_inspector->rateHz(msgid), 0, 'f', 1));
  }
}

void InspectorWindow::onMessageSelectionChanged()
{
  refreshFieldTable();
  refreshRatesDisplay();

  // Rebind the checkbox/combo handlers for the newly-selected message's
  // msgid. Only done on selection change (not on every periodic
  // refreshFieldTable() tick) since it's the same handler logic each time,
  // just closing over a different msgid.
  const quint32 msgid = _inspector->msgidForLabel(selectedLabel());
  disconnect(_fieldTable, &QTableWidget::itemChanged, this, nullptr);
  connect(_fieldTable, &QTableWidget::itemChanged, this, [this, msgid](QTableWidgetItem* item) {
    if (item->column() != 0 || !(item->flags() & Qt::ItemIsUserCheckable))
    {
      return;
    }
    const QString name = item->text();
    const QString key = fieldKey(msgid, name);
    auto* combo = qobject_cast<QComboBox*>(_fieldTable->cellWidget(item->row(), 2));
    const int plotIndex = combo ? combo->currentIndex() : 0;

    if (item->checkState() == Qt::Checked)
    {
      _plottedFields.insert(key, PlottedField{ msgid, name, plotIndex });
      if (plotIndex >= 0 && plotIndex < _plots.size())
      {
        _plots[plotIndex]->addSeries(seriesDisplayName(msgid, name));
      }
    }
    else
    {
      auto it = _plottedFields.find(key);
      if (it != _plottedFields.end())
      {
        if (it->plotIndex >= 0 && it->plotIndex < _plots.size())
        {
          _plots[it->plotIndex]->removeSeries(seriesDisplayName(msgid, name));
        }
        _plottedFields.erase(it);
      }
    }
  });
}

void InspectorWindow::refreshFieldTable()
{
  const QString label = selectedLabel();
  if (label.isEmpty())
  {
    _fieldTable->setRowCount(0);
    return;
  }

  const quint32 msgid = _inspector->msgidForLabel(label);
  const QVector<MavlinkInspector::Field> fields = _inspector->fields(msgid);

  const QSignalBlocker blocker(_fieldTable);

  const bool messageChanged = !_hasFieldTableMsgid || _fieldTableMsgid != msgid;
  if (messageChanged)
  {
    // A different message than last time: row 0 (say) previously held some
    // other message's field, complete with a combo box whose click handler
    // closure still captures that old field's name/msgid. Reusing it here
    // would silently do nothing sensible when the user tries to retarget
    // it, so wipe the table and rebuild every row/widget from scratch.
    _fieldTable->setRowCount(0);
    _fieldTableMsgid = msgid;
    _hasFieldTableMsgid = true;
  }

  if (_fieldTable->rowCount() != fields.size())
  {
    _fieldTable->setRowCount(fields.size());
  }

  for (int row = 0; row < fields.size(); ++row)
  {
    const MavlinkInspector::Field& field = fields.at(row);
    const QString key = fieldKey(msgid, field.name);

    auto* nameItem = _fieldTable->item(row, 0);
    if (!nameItem)
    {
      nameItem = new QTableWidgetItem();
      if (field.isNumeric)
      {
        nameItem->setFlags(nameItem->flags() | Qt::ItemIsUserCheckable);
      }
      _fieldTable->setItem(row, 0, nameItem);
    }
    nameItem->setText(field.name);

    auto* valueItem = _fieldTable->item(row, 1);
    if (!valueItem)
    {
      valueItem = new QTableWidgetItem();
      valueItem->setFlags(valueItem->flags() & ~Qt::ItemIsEditable);
      _fieldTable->setItem(row, 1, valueItem);
    }
    valueItem->setText(field.displayValue);

    if (field.isNumeric)
    {
      auto it = _plottedFields.constFind(key);
      const bool checked = it != _plottedFields.constEnd();
      nameItem->setCheckState(checked ? Qt::Checked : Qt::Unchecked);

      auto* combo = qobject_cast<QComboBox*>(_fieldTable->cellWidget(row, 2));
      if (!combo)
      {
        combo = new QComboBox(_fieldTable);
        // A plain combo blends into the table and is easy to miss - give
        // it a visible border/background so it reads as an interactive
        // control at a glance.
        combo->setStyleSheet(
            "QComboBox { border: 1px solid #1565c0; border-radius: 3px; padding: 2px 4px; background: #e3f2fd; }");
        for (int i = 0; i < _plots.size(); ++i)
        {
          combo->addItem(QString("Plot %1").arg(i + 1));
        }
        _fieldTable->setCellWidget(row, 2, combo);
        connect(combo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, msgid, field](int newIndex) {
          const QString k = fieldKey(msgid, field.name);
          auto plottedIt = _plottedFields.find(k);
          if (plottedIt == _plottedFields.end())
          {
            return;  // not currently checked - combo choice takes effect next time it's checked
          }
          const int oldIndex = plottedIt->plotIndex;
          if (oldIndex == newIndex || oldIndex < 0 || oldIndex >= _plots.size())
          {
            plottedIt->plotIndex = newIndex;
            return;
          }
          _plots[oldIndex]->removeSeries(seriesDisplayName(msgid, field.name));
          plottedIt->plotIndex = newIndex;
          if (newIndex >= 0 && newIndex < _plots.size())
          {
            _plots[newIndex]->addSeries(seriesDisplayName(msgid, field.name));
          }
        });
      }
      const QSignalBlocker comboBlocker(combo);
      combo->setCurrentIndex(checked ? qBound(0, it->plotIndex, _plots.size() - 1) : combo->currentIndex());
    }
  }
}

void InspectorWindow::sampleCheckedFields()
{
  for (auto it = _plottedFields.constBegin(); it != _plottedFields.constEnd(); ++it)
  {
    const PlottedField& plotted = it.value();
    if (plotted.plotIndex < 0 || plotted.plotIndex >= _plots.size())
    {
      continue;
    }

    const QVector<MavlinkInspector::Field> fields = _inspector->fields(plotted.msgid);
    for (const MavlinkInspector::Field& field : fields)
    {
      if (field.name == plotted.fieldName && field.isNumeric)
      {
        _plots[plotted.plotIndex]->pushSample(seriesDisplayName(plotted.msgid, field.name), field.numericValue);
        break;
      }
    }
  }

  for (PlotWidget* plot : _plots)
  {
    plot->update();
  }
}
