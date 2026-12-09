#include "inspector_window.h"

#include "screen_scaling.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QMimeData>
#include <QDrag>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSettings>
#include <QSignalBlocker>
#include <QSplitter>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

namespace
{
constexpr int kSampleIntervalMs = 200;
// A live 3D view keeps a rolling window rather than growing without
// bound: at one sample per tick this is a little over an hour of flight,
// and the shape being looked at is the recent part of it.
constexpr int kMax3DPoints = 20000;
constexpr char kTlogLastDirKey[] = "inspector/tlogLastDir";

QString formatByteCount(quint64 bytes)
{
  if (bytes >= 1024ULL * 1024ULL)
  {
    return QString("%1 MB").arg(bytes / (1024.0 * 1024.0), 0, 'f', 2);
  }
  if (bytes >= 1024ULL)
  {
    return QString("%1 KB").arg(bytes / 1024.0, 0, 'f', 1);
  }
  return QString("%1 B").arg(bytes);
}

}  // namespace

InspectorFieldTable::InspectorFieldTable(int rows, int columns, QWidget* parent)
  : QTableWidget(rows, columns, parent)
{
}

#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
QMimeData* InspectorFieldTable::mimeData(const QList<QTableWidgetItem*>& items) const
#else
QMimeData* InspectorFieldTable::mimeData(const QList<QTableWidgetItem*> items) const
#endif
{
  // Each plottable row carries "<msgid>\t<fieldName>" in Qt::UserRole;
  // rows for non-numeric fields carry nothing and are skipped.
  QStringList payload;
  for (QTableWidgetItem* item : items)
  {
    if (item->column() != 0)
    {
      continue;  // a row selection yields one item per column
    }
    const QString entry = item->data(Qt::UserRole).toString();
    if (!entry.isEmpty() && !payload.contains(entry))
    {
      payload.append(entry);
    }
  }
  if (payload.isEmpty())
  {
    return nullptr;
  }

  auto* mime = new QMimeData;
  mime->setData(inspectorCurveMimeType(), payload.join('\n').toUtf8());
  return mime;
}

InspectorWindow::InspectorWindow(MavlinkInspector* inspector, QWidget* parent)
  : QWidget(parent), _inspector(inspector)
{
  setWindowTitle("MAVLink Inspector");
  setWindowFlag(Qt::Window);
  // Desktop size, clamped to the screen if it does not fit (and kept
  // as-is if the screen cannot be measured) - see screen_scaling.h.
  ScreenScaling::applyPreferredSize(this, 1100, 650);

  auto* mainLayout = new QVBoxLayout(this);
  mainLayout->setContentsMargins(0, 0, 0, 0);
  mainLayout->setSpacing(0);

  auto* topBar = new QHBoxLayout;
  topBar->setContentsMargins(8, 6, 8, 4);
  topBar->setSpacing(8);

  _recordTlogButton = new QPushButton("Record .tlog", this);
  _recordTlogButton->setToolTip("Record all received MAVLink messages to a .tlog telemetry log file.");
  connect(_recordTlogButton, &QPushButton::clicked, this, &InspectorWindow::toggleTlogRecording);
  topBar->addWidget(_recordTlogButton);

  _recordStatusLabel = new QLabel(this);
  _recordStatusLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
  topBar->addWidget(_recordStatusLabel);
  topBar->addStretch();
  mainLayout->addLayout(topBar);

  // A splitter (rather than plain stretch factors) so the user can drag to
  // resize each panel - the plot column defaults much wider than the two
  // list panels, but isn't locked to that.
  auto* splitter = new QSplitter(Qt::Horizontal, this);
  mainLayout->addWidget(splitter, /*stretch=*/1);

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
  _fieldTable = new InspectorFieldTable(0, 2, middlePane);
  _fieldTable->setHorizontalHeaderLabels({ "Field", "Value" });
  _fieldTable->horizontalHeader()->setStretchLastSection(true);
  _fieldTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  // Drag-to-plot replaces the old per-row "Target Plot" combo: which plot
  // a field goes to is decided by where it is dropped, as in PlotJuggler.
  _fieldTable->setDragEnabled(true);
  _fieldTable->setDragDropMode(QAbstractItemView::DragOnly);
  _fieldTable->setSelectionBehavior(QAbstractItemView::SelectRows);
  _fieldTable->setSelectionMode(QAbstractItemView::ExtendedSelection);
  _fieldTable->verticalHeader()->setVisible(false);
  _fieldTable->verticalHeader()->setDefaultSectionSize(30);
  _fieldTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
  middleColumn->addWidget(_fieldTable);

  // A 3D plot needs three fields at once and a window of its own, so it
  // is a button on the selection rather than another drop target.
  auto* plot3DButton = new QPushButton("3D Plot of Selection", middlePane);
  plot3DButton->setToolTip("Select exactly three numeric fields above, then plot them\n"
                           "against each other in a rotatable 3D view, updating live.\n\n"
                           "The axes follow the order the fields appear in the table.");
  connect(plot3DButton, &QPushButton::clicked, this, &InspectorWindow::openPlot3D);
  middleColumn->addWidget(plot3DButton);

  middleColumn->addWidget(new QLabel("Drag fields onto a plot to graph them.\n"
                                      "Right-click a plot to remove curves.",
                                      middlePane));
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
  connect(_inspector, &MavlinkInspector::tlogRecordingChanged, this, &InspectorWindow::updateRecordingUi);
  connect(_inspector, &MavlinkInspector::tlogRecordingError, this, [this](const QString& message) {
    QMessageBox::warning(this, "Record .tlog", message);
  });

  auto* sampleTimer = new QTimer(this);
  connect(sampleTimer, &QTimer::timeout, this, [this]() {
    refreshFieldTable();
    sampleCheckedFields();
    if (_inspector->isTlogRecording())
    {
      updateRecordingUi();
    }
  });
  sampleTimer->start(kSampleIntervalMs);

  refreshMessageList();
  updateRecordingUi();
}

void InspectorWindow::toggleTlogRecording()
{
  if (_inspector->isTlogRecording())
  {
    _lastRecordedFilePath = _inspector->tlogFilePath();
    _lastRecordedMessages = _inspector->recordedMessageCount();
    _lastRecordedBytes = _inspector->recordedBytes();
    _hasCompletedRecording = true;
    _inspector->stopTlogRecording();
    return;
  }

  QSettings settings("autopilot_tools", "autopilot_tools");
  const QString lastDir = settings.value(kTlogLastDirKey, QDir::homePath()).toString();
  const QString defaultName =
      QString("mavlink_%1.tlog").arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss"));
  const QString suggested = QDir(lastDir).filePath(defaultName);

  QString path = QFileDialog::getSaveFileName(this, "Record MAVLink Telemetry Log", suggested,
                                              "MAVLink Telemetry Log (*.tlog);;All Files (*)");
  if (path.isEmpty())
  {
    return;
  }

  if (QFileInfo(path).suffix().isEmpty())
  {
    path += ".tlog";
  }

  settings.setValue(kTlogLastDirKey, QFileInfo(path).absolutePath());

  QString errorMessage;
  if (!_inspector->startTlogRecording(path, &errorMessage))
  {
    QMessageBox::warning(this, "Record .tlog",
                         QString("Could not open \"%1\" for writing:\n%2").arg(path, errorMessage));
    return;
  }
  _hasCompletedRecording = false;
}

void InspectorWindow::updateRecordingUi()
{
  if (_inspector->isTlogRecording())
  {
    _recordTlogButton->setText("Stop Recording");
    _recordTlogButton->setStyleSheet(
        "QPushButton { background-color: #c62828; color: white; font-weight: bold; padding: 5px 12px; "
        "border-radius: 4px; }"
        "QPushButton:hover { background-color: #e53935; }");
    const QString fileName = QFileInfo(_inspector->tlogFilePath()).fileName();
    _recordStatusLabel->setText(QString("Recording to %1 - %2 msgs (%3)")
                                    .arg(fileName)
                                    .arg(_inspector->recordedMessageCount())
                                    .arg(formatByteCount(_inspector->recordedBytes())));
    _recordStatusLabel->setToolTip(_inspector->tlogFilePath());
  }
  else
  {
    _recordTlogButton->setText("Record .tlog");
    _recordTlogButton->setStyleSheet(
        "QPushButton { background-color: #1e7d32; color: white; font-weight: bold; padding: 5px 12px; "
        "border-radius: 4px; }"
        "QPushButton:hover { background-color: #26963f; }");
    if (_hasCompletedRecording)
    {
      const QString fileName = QFileInfo(_lastRecordedFilePath).fileName();
      _recordStatusLabel->setText(QString("Saved %1 msgs (%2) to %3")
                                      .arg(_lastRecordedMessages)
                                      .arg(formatByteCount(_lastRecordedBytes))
                                      .arg(fileName));
      _recordStatusLabel->setToolTip(_lastRecordedFilePath);
    }
    else
    {
      _recordStatusLabel->clear();
      _recordStatusLabel->setToolTip(QString());
    }
  }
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
  connect(plot, &PlotWidget::curvesDropped, this, [this, plot](const QStringList& payload) {
    onCurvesDropped(_plots.indexOf(plot), payload);
  });
  connect(plot, &PlotWidget::curveRemovedByUser, this, [this, plot](const QString& name) {
    onCurveRemoved(_plots.indexOf(plot), name);
  });
}

void InspectorWindow::openPlot3D()
{
  const QString label = selectedLabel();
  if (label.isEmpty())
  {
    return;
  }
  const quint32 msgid = _inspector->msgidForLabel(label);

  // Numeric fields only, in table order - the same order the axes are
  // assigned in, which the button's tooltip states.
  QStringList fields;
  for (int row = 0; row < _fieldTable->rowCount(); ++row)
  {
    QTableWidgetItem* item = _fieldTable->item(row, 0);
    if (item && item->isSelected() && !item->data(Qt::UserRole).toString().isEmpty())
    {
      fields.append(item->text());
    }
  }

  if (fields.size() != 3)
  {
    QMessageBox::information(this, "3D plot",
                             "Select exactly three numeric fields in the table "
                             "(ctrl-click or shift-click), then press this button.\n\n"
                             "They become the X, Y and Z axes of a 3D plot that fills "
                             "in as telemetry arrives.");
    return;
  }

  auto* window = new QWidget(this, Qt::Window);
  window->setAttribute(Qt::WA_DeleteOnClose);
  window->setWindowTitle(QString("3D Plot - %1 - %2").arg(label, fields.join(", ")));
  ScreenScaling::applyPreferredSize(window, 720, 600);

  auto* layout = new QVBoxLayout(window);
  auto* toolbar = new QHBoxLayout;
  auto* view = new ULog3DPlotWidget(window);

  auto* viewCombo = new QComboBox(window);
  for (int v = ULog3DPlotWidget::FrontView; v <= ULog3DPlotWidget::ObliqueView; ++v)
  {
    viewCombo->addItem(
        ULog3DPlotWidget::standardViewName(static_cast<ULog3DPlotWidget::StandardView>(v)), v);
  }
  viewCombo->addItem("Custom", -1);
  connect(viewCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), view, [view, viewCombo](int index) {
    const int standard = viewCombo->itemData(index).toInt();
    if (standard >= 0)
    {
      view->setStandardView(static_cast<ULog3DPlotWidget::StandardView>(standard));
    }
  });
  connect(view, &ULog3DPlotWidget::orientationChanged, viewCombo, [view, viewCombo]() {
    const int index = viewCombo->findData(view->currentStandardView());
    if (index >= 0 && index != viewCombo->currentIndex())
    {
      const QSignalBlocker blocker(viewCombo);
      viewCombo->setCurrentIndex(index);
    }
  });

  auto* styleCombo = new QComboBox(window);
  styleCombo->addItem("Points + line", ULog3DPlotWidget::PointsAndLine);
  styleCombo->addItem("Points", ULog3DPlotWidget::Points);
  styleCombo->addItem("Line", ULog3DPlotWidget::Line);
  connect(styleCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), view, [view, styleCombo](int index) {
    view->setStyle(static_cast<ULog3DPlotWidget::Style>(styleCombo->itemData(index).toInt()));
  });

  auto* equalAxes = new QCheckBox("Equal axes", window);
  equalAxes->setChecked(true);
  connect(equalAxes, &QCheckBox::toggled, view, &ULog3DPlotWidget::setEqualAxes);

  auto* colorByTime = new QCheckBox("Colour by time", window);
  colorByTime->setChecked(true);
  colorByTime->setToolTip("Blue at the oldest sample still held, red at the newest.");
  connect(colorByTime, &QCheckBox::toggled, view, &ULog3DPlotWidget::setColorByTime);

  auto* clearButton = new QPushButton("Clear", window);
  clearButton->setToolTip("Throw away what has been collected and start again.");
  connect(clearButton, &QPushButton::clicked, view, &ULog3DPlotWidget::clear);

  toolbar->addWidget(new QLabel("View:", window));
  toolbar->addWidget(viewCombo);
  toolbar->addWidget(new QLabel("Draw:", window));
  toolbar->addWidget(styleCombo);
  toolbar->addWidget(equalAxes);
  toolbar->addWidget(colorByTime);
  toolbar->addWidget(clearButton);
  toolbar->addStretch();
  layout->addLayout(toolbar);
  layout->addWidget(view, /*stretch=*/1);

  view->setSeries({}, fields[0], fields[1], fields[2]);
  view->setPlaceholder(QString("Waiting for %1...").arg(label));
  window->show();

  Plot3DView open;
  open.view = view;
  open.window = window;
  open.msgid = msgid;
  open.fields = fields;
  open.clock.start();
  _plot3DViews.append(open);
}

void InspectorWindow::sample3DViews()
{
  for (int i = static_cast<int>(_plot3DViews.size()) - 1; i >= 0; --i)
  {
    Plot3DView& open = _plot3DViews[i];
    if (open.view.isNull())
    {
      _plot3DViews.remove(i);  // the window has been closed
      continue;
    }

    // One point per tick, from the message's most recent instance - the
    // same snapshot the 2D plots and the field table are reading.
    const QVector<MavlinkInspector::Field> fields = _inspector->fields(open.msgid);
    double axes[3] = { 0.0, 0.0, 0.0 };
    int found = 0;
    for (const MavlinkInspector::Field& field : fields)
    {
      if (!field.isNumeric)
      {
        continue;
      }
      const int axis = static_cast<int>(open.fields.indexOf(field.name));
      if (axis >= 0)
      {
        axes[axis] = field.numericValue;
        ++found;
      }
    }
    if (found != 3)
    {
      continue;  // the message has not arrived yet, or has stopped
    }

    ULog3DPoint point;
    point.x = axes[0];
    point.y = axes[1];
    point.z = axes[2];
    point.t = open.clock.elapsed() / 1000.0;
    open.view->appendPoint(point, kMax3DPoints);
  }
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
}

void InspectorWindow::onCurvesDropped(int plotIndex, const QStringList& payload)
{
  if (plotIndex < 0 || plotIndex >= _plots.size())
  {
    return;
  }

  for (const QString& entry : payload)
  {
    const int tab = entry.indexOf('\t');
    if (tab <= 0)
    {
      continue;
    }
    bool ok = false;
    const quint32 msgid = entry.left(tab).toUInt(&ok);
    if (!ok)
    {
      continue;
    }
    const QString fieldName = entry.mid(tab + 1);
    const QString series = seriesDisplayName(msgid, fieldName);

    // Already on this plot? Dropping again is a no-op rather than a
    // duplicate series.
    bool exists = false;
    for (const PlottedField& p : _plottedFields)
    {
      if (p.plotIndex == plotIndex && p.msgid == msgid && p.fieldName == fieldName)
      {
        exists = true;
        break;
      }
    }
    if (exists)
    {
      continue;
    }

    _plots[plotIndex]->addSeries(series);
    _plottedFields.append(PlottedField{ msgid, fieldName, plotIndex });
  }
}

void InspectorWindow::onCurveRemoved(int plotIndex, const QString& seriesName)
{
  for (auto it = _plottedFields.begin(); it != _plottedFields.end();)
  {
    if (it->plotIndex == plotIndex && seriesDisplayName(it->msgid, it->fieldName) == seriesName)
    {
      it = _plottedFields.erase(it);
    }
    else
    {
      ++it;
    }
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
    // other message's field, so wipe the table rather than reuse rows that
    // still carry the old message's drag payload.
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

    auto* nameItem = _fieldTable->item(row, 0);
    if (!nameItem)
    {
      nameItem = new QTableWidgetItem();
      nameItem->setFlags(nameItem->flags() & ~Qt::ItemIsEditable);
      _fieldTable->setItem(row, 0, nameItem);
    }
    nameItem->setText(field.name);

    // Only numeric fields can be plotted, so only they are draggable; the
    // payload the plots receive is carried on the row itself.
    if (field.isNumeric)
    {
      nameItem->setFlags(nameItem->flags() | Qt::ItemIsDragEnabled);
      nameItem->setData(Qt::UserRole, QString("%1\t%2").arg(msgid).arg(field.name));
    }
    else
    {
      nameItem->setFlags(nameItem->flags() & ~Qt::ItemIsDragEnabled);
      nameItem->setData(Qt::UserRole, QVariant());
    }

    auto* valueItem = _fieldTable->item(row, 1);
    if (!valueItem)
    {
      valueItem = new QTableWidgetItem();
      valueItem->setFlags(valueItem->flags() & ~Qt::ItemIsEditable);
      _fieldTable->setItem(row, 1, valueItem);
    }
    valueItem->setText(field.displayValue);
  }
}

void InspectorWindow::sampleCheckedFields()
{
  for (const PlottedField& plotted : _plottedFields)
  {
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

  sample3DViews();
}
