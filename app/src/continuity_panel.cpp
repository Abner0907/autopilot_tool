#include "continuity_panel.h"
#include "mcap_continuity.h"

#include <QAbstractTableModel>
#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QMenu>
#include <QPainter>
#include <QPushButton>
#include <QSaveFile>
#include <QSignalBlocker>
#include <QSplitter>
#include <QTableWidget>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>

namespace
{
using continuity::Event;
using continuity::Stream;
using Streams = std::vector<const Stream*>;
const QString allSensors = QStringLiteral("IMU + All CSI");
const QColor ink("#19364b"), muted("#526b7d"), grid("#dce5ec"), red("#be392c"), amber("#b9600e");
const QColor colors[] = {QColor("#176abb"), QColor("#008474"), QColor("#8952b4")};

QString number(double v, int digits = 2)
{
  return std::isfinite(v) ? QString::number(v, 'f', digits) : "N/A";
}

QString id(qint64 v)
{
  return v < 0 ? "—" : QString::number(v);
}

struct Entry
{
  const Stream* stream;
  const Event* event;
};
}  // namespace

class TimingEvents : public QAbstractTableModel
{
public:
  using QAbstractTableModel::QAbstractTableModel;
  std::vector<Entry> entries;
  int longest = -1;

  void reset(const Streams& streams)
  {
    beginResetModel();
    entries.clear();
    longest = -1;
    for (auto* s : streams)
      for (const auto& e : s->events)
        entries.push_back({s, &e});
    if (streams.size() > 1 || (!streams.empty() && !streams.front()->imu))
      std::stable_sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) {
        return a.event->start < b.event->start;
      });
    for (int i = 0; i < int(entries.size()); ++i)
      if (entries[i].event->gap() && (longest < 0 || entries[i].event->dt > entries[longest].event->dt))
        longest = i;
    endResetModel();
  }

  int rowCount(const QModelIndex& parent = {}) const override { return parent.isValid() ? 0 : int(entries.size()); }
  int columnCount(const QModelIndex& parent = {}) const override { return parent.isValid() ? 0 : 9; }
  QVariant headerData(int col, Qt::Orientation orientation, int role) const override
  {
    static const QStringList labels = {"Stream", "Start (s)", "End (s)", "Event", "Δt (ms)",
                                       "Previous ID", "Next ID", "Missing IDs", "Est. slots"};
    if (role == Qt::DisplayRole && orientation == Qt::Horizontal)
      return labels.value(col);
    return {};
  }
  QVariant data(const QModelIndex& index, int role) const override
  {
    if (!index.isValid())
      return {};
    const auto& row = entries[index.row()];
    const auto& e = *row.event;
    if (role == Qt::ForegroundRole && index.column() == 3)
      return e.gap() || e.dt <= 0 ? red : amber;
    if (role == Qt::ToolTipRole)
      return row.stream->topic + "   /   " + row.stream->counter + "\n" + e.kinds;
    if (role != Qt::DisplayRole)
      return {};
    switch (index.column())
    {
      case 0: return row.stream->label;
      case 1: return number(e.start, 6);
      case 2: return number(e.end, 6);
      case 3: return e.kinds;
      case 4: return number(e.dt, 6);
      case 5: return id(e.before);
      case 6: return id(e.after);
      case 7: return id(e.missing);
      case 8: return id(e.estimated);
    }
    return {};
  }
};

class TimingChart : public QWidget
{
public:
  using QWidget::QWidget;
  Streams streams;
  double first = 0, last = 1, duration = 1;
  QString fileName;
  const Event* selected = nullptr;

  // setReport orders the IMU first, then cameras by CSI number.
  bool combined() const { return streams.size() > 1 && streams.front()->imu; }
  int leftMargin() const { return combined() ? 190 : 114; }

  void range(double left, double right)
  {
    first = std::clamp(left, 0., duration - .001);
    last = std::clamp(right, std::min(first + .001, duration), duration);
    update();
  }

  void paintEvent(QPaintEvent*) override
  {
    QPainter p(this);
    draw(p, width(), height());
  }

  void wheelEvent(QWheelEvent* e) override
  {
    if (streams.empty())
      return;
    const double fraction = std::clamp((e->position().x() - leftMargin()) /
                                       std::max(1, width() - leftMargin() - 33), 0., 1.);
    const double anchor = first + fraction * (last - first);
    const double scale = e->angleDelta().y() > 0 ? .7 : 1. / .7;
    range(anchor + (first - anchor) * scale, anchor + (last - anchor) * scale);
    e->accept();
  }

  void draw(QPainter& p, int w, int h) const
  {
    p.fillRect(0, 0, w, h, Qt::white);
    if (streams.empty())
      return;
    const bool imuDetail = streams.size() == 1 && streams.front()->imu;
    const int lanes = imuDetail ? 4 : int(streams.size());
    const int left = leftMargin(), width = w - left - 33;
    const int top = 37, step = (h - top - 34) / lanes;
    if (width < 1 || step < 12)
    {
      p.setPen(muted);
      p.drawText(rect(), Qt::AlignCenter, "Select a single stream or increase the chart height.");
      return;
    }
    const auto x = [&](double t) { return left + width * (t - first) / (last - first); };
    QFont bold = p.font();
    bold.setBold(true);
    p.save();
    p.setFont(bold);
    p.setPen(ink);
    const auto* head = streams.front();
    const QString title = (combined() ? allSensors : streams.size() > 1 ? QString("All cameras") : head->topic)
                          + "    /    " + fileName;
    p.drawText(12, 20, p.fontMetrics().elidedText(title, Qt::ElideMiddle, std::max(60, w - 570)));
    p.restore();
    p.setPen(muted);
    const QString scale = QString("Reference %1 Hz     Gap > %2 ms").arg(number(1000 / head->period), number(head->limit, 4));
    const QString legend = combined() ? QString("Δt (ms)    ·    Independent scales    ·    Timing red    Sequence orange")
                                      : scale + (imuDetail ? "      X blue    Y teal    Z purple"
                                                           : "      Timing red    Sequence orange");
    p.drawText(QRect(0, 3, w - 13, 23), Qt::AlignRight | Qt::AlignVCenter, legend);
    for (int tick = 0; tick <= 8; ++tick)
    {
      const double t = first + (last - first) * tick / 8.;
      const int px = qRound(x(t));
      p.setPen(grid);
      p.drawLine(px, top, px, top + step * lanes - 6);
      p.setPen(muted);
      p.drawText(QRect(px - 43, top + step * lanes, 86, 20), Qt::AlignHCenter,
                 number(t, last - first < 1 ? 4 : 2));
    }
    p.drawText(12, h - 19, "Log time (s)");
    for (int lane = 0; lane < lanes; ++lane)
    {
      const auto& s = *streams[imuDetail ? 0 : lane];
      const int y = top + lane * step;
      const QRect plot(left, y, width, step - 7);
      const bool interval = !imuDetail || lane == 0;
      const bool sequence = imuDetail && lane == 1;
      const int axes = interval || sequence ? 1 : 3;
      const auto label = !imuDetail ? s.label + " · ms" :
          QStringList{"Δt · ms", "Lost IDs", "m/s²", "rad/s"}[lane];
      p.setPen(ink);
      if (combined())
      {
        const int line = p.fontMetrics().height();
        const bool showLimit = plot.height() >= 3 * line;
        const bool showRate = plot.height() >= 2 * line;
        const int start = y + (plot.height() - line * (1 + showRate + showLimit)) / 2;
        p.save();
        p.setFont(bold);
        p.drawText(QRect(9, start, 98, line), Qt::AlignVCenter, s.label);
        p.restore();
        p.setPen(muted);
        if (showRate)
          p.drawText(QRect(9, start + line, 105, line), Qt::AlignVCenter, number(1000 / s.period) + " Hz");
        if (showLimit)
          p.drawText(QRect(9, start + 2 * line, 115, line), Qt::AlignVCenter, "Gap > " + number(s.limit) + " ms");
      }
      else
        p.drawText(QRect(9, plot.top(), left - 10, plot.height()), Qt::AlignVCenter, label);
      p.setPen(grid);
      p.drawLine(plot.bottomLeft(), plot.bottomRight());
      if (s.samples.size() < 2 || (sequence && !s.known))
      {
        p.setPen(red);
        p.drawText(plot, Qt::AlignCenter, sequence ? "No sequence pairs" : "Insufficient samples");
        continue;
      }
      double lo = 0, hi = sequence ? 1 : 0;
      if (sequence)
      {
        for (const auto& e : s.events)
          if (e.end >= first && e.end <= last)
            hi = std::max(hi, double(e.missing));
      }
      else
      {
        lo = interval && std::isfinite(s.period) ? s.period : 1e100;
        hi = interval && std::isfinite(s.period) ? s.period : -1e100;
      }
      bool hasSuspect = false;
      auto value = [&](size_t i, int axis) {
        return interval ? s.samples[i].dt : s.axes[i][(lane - 2) * 3 + axis];
      };
      // Min/max per horizontal pixel preserves spikes without drawing hundreds
      // of thousands of overlapping marks, or connecting across missing data.
      struct Bin { double min = 1e100, max = -1e100; };
      std::vector<Bin> bins(size_t(width + 1) * axes);
      if (!sequence)
        for (size_t i = 0; i < s.samples.size(); ++i)
        {
          const auto t = s.samples[i].t;
          if (t < first || t > last)
            continue;
          if (!interval && s.samples[i].suspect)
          {
            hasSuspect = true;
            continue;
          }
          const int col = qRound(x(t)) - left;
          for (int a = 0; a < axes; ++a)
          {
            const auto v = value(i, a);
            if (!std::isfinite(v))
              continue;
            auto& bin = bins[col * axes + a];
            bin.min = std::min(bin.min, v);
            bin.max = std::max(bin.max, v);
            lo = std::min(lo, v);
            hi = std::max(hi, v);
          }
        }
      if (hasSuspect)
      {
        p.setPen(QPen(red, 3));
        for (const auto& row : s.samples)
          if (row.suspect && row.t >= first && row.t <= last)
            p.drawPoint(QPointF(x(row.t), y + 4));
      }
      if (hi < lo)
        continue;
      if (hi == lo)
      {
        lo -= .01;
        hi += .01;
      }
      auto py = [&](double v) { return plot.bottom() - 3 - (v - lo) / (hi - lo) * (plot.height() - 7); };
      p.setPen(muted);
      for (double v : {lo, hi})
        if (plot.height() >= 34 || v == hi)
          p.drawText(QRect(combined() ? 117 : 55, v == hi ? plot.top() : plot.bottom() - 17,
                           combined() ? 68 : 54, 17), Qt::AlignRight,
                     combined() && std::abs(v) >= 1000 ? number(v, 0) : QString::number(v, 'g', 4));
      p.save();
      p.setClipRect(plot.adjusted(0, 0, 1, 1));
      if (combined() && selected)
      {
        const double a = x(std::clamp(std::min(selected->start, selected->end), first, last));
        const double b = x(std::clamp(std::max(selected->start, selected->end), first, last));
        if (a < b)
          p.fillRect(QRectF(a, y, b - a, plot.height()), QColor(23, 106, 187, 20));
      }
      if (interval && std::isfinite(s.period))
      {
        p.setPen(QPen(colors[1], 1, Qt::DashLine));
        p.drawLine(QPointF(left, py(s.period)), QPointF(left + width, py(s.period)));
      }
      if (!sequence)
        for (int a = 0; a < axes; ++a)
        {
          p.setPen(QPen(colors[a], interval ? 2.5 : 1.3));
          for (int i = 0; i <= width; ++i)
          {
            const auto& bin = bins[i * axes + a];
            if (bin.min <= bin.max)
              p.drawLine(QPointF(left + i, py(bin.min)), QPointF(left + i, py(bin.max) - 1.2));
          }
        }
      for (const auto& e : s.events)
      {
        if (std::max(e.start, e.end) < first || std::min(e.start, e.end) > last)
          continue;
        const double a = x(std::clamp(std::min(e.start, e.end), first, last));
        const double b = x(std::clamp(std::max(e.start, e.end), first, last));
        if (e.gap() || selected == &e)
          p.fillRect(QRectF(a, y, std::max(2., b - a), plot.height()), QColor(225, 78, 45, 42));
        if (sequence && (e.kinds.contains("Duplicate seq") || e.kinds.contains("Seq reset/reorder")))
        {
          p.setPen(QPen(red, 2));
          p.drawLine(QPointF(b, y), QPointF(b, y + 9));
        }
        if (sequence && e.missing > 0)
        {
          p.setPen(QPen(amber, 3));
          p.drawLine(QPointF(b, py(0)), QPointF(b, py(e.missing)));
        }
        if (interval && std::isfinite(e.dt) && e.end >= first && e.end <= last)
        {
          const bool timing = e.gap() || e.dt <= 0 || e.end < e.start || e.dt < s.period / 2;
          p.setPen(Qt::NoPen);
          p.setBrush(timing ? red : amber);
          p.drawEllipse(QPointF(x(e.end), py(std::clamp(e.dt, lo, hi))), 3., 3.);
        }
      }
      p.restore();
    }
  }
};

ContinuityPanel::ContinuityPanel(QWidget* parent, QMenu* exports) : QWidget(parent)
{
  auto* layout = new QVBoxLayout(this);
  auto* toolbar = new QHBoxLayout;
  auto* title = new QLabel("<b>Continuity</b>   ·   IMU and camera timing", this);
  toolbar->addWidget(title);
  toolbar->addStretch();
  _stream = new QComboBox(this);
  _stream->setObjectName("continuityStream");
  _stream->setMinimumWidth(145);
  toolbar->addWidget(_stream);
  _full = new QPushButton("Full range", this);
  _longest = new QPushButton("Longest gap", this);
  _csv = new QPushButton("Events CSV...", this);
  _png = new QPushButton("Save PNG...", this);
  toolbar->addWidget(_full);
  toolbar->addWidget(_longest);
  if (exports)
    exports->addSeparator();
  for (auto* button : {_csv, _png})
  {
    if (!exports)
      toolbar->addWidget(button);
    else
    {
      button->hide();
      auto* item = exports->addAction(button->text(), button, &QPushButton::click);
      connect(exports, &QMenu::aboutToShow, button, [item, button] { item->setEnabled(button->isEnabled()); });
    }
  }
  layout->addLayout(toolbar);

  _summary = new QTableWidget(0, 13, this);
  _summary->setObjectName("continuitySummary");
  _summary->setHorizontalHeaderLabels({"Stream", "Samples", "Hz", "P99 ms", "Max ms", "Gaps", "Est. slots",
                                       "Missing IDs", "Dup.", "Resets", "Faults", "Events", "Counter"});
  _summary->setEditTriggers(QAbstractItemView::NoEditTriggers);
  _summary->verticalHeader()->hide();
  _summary->verticalHeader()->setDefaultSectionSize(25);
  _summary->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  _summary->horizontalHeader()->setSectionResizeMode(12, QHeaderView::ResizeToContents);
  _summary->setSelectionBehavior(QAbstractItemView::SelectRows);
  _summary->setSelectionMode(QAbstractItemView::SingleSelection);
  _summary->setAlternatingRowColors(true);
  layout->addWidget(_summary);
  _status = new QLabel(this);
  _status->setTextFormat(Qt::PlainText);
  _status->setWordWrap(true);
  layout->addWidget(_status);
  auto* split = new QSplitter(Qt::Vertical, this);
  _chart = new TimingChart(split);
  _chart->setMinimumHeight(190);
  _chart->setToolTip("Scroll to zoom. Click an event below to inspect its interval.");
  _events = new QTableView(split);
  _events->setObjectName("continuityEvents");
  _model = new TimingEvents(this);
  _events->setModel(_model);
  _events->verticalHeader()->hide();
  _events->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  _events->horizontalHeader()->setSectionResizeMode(3, QHeaderView::Interactive);
  _events->setColumnWidth(3, 275);
  _events->setSelectionBehavior(QAbstractItemView::SelectRows);
  _events->setSelectionMode(QAbstractItemView::SingleSelection);
  _events->setAlternatingRowColors(true);
  split->setSizes({370, 110});
  layout->addWidget(split, 1);
  auto* note = new QLabel("File order  ·  Intervals use mono_ns when both samples have it, otherwise log time.  "
                          "Missing IDs and estimated slots can overlap. Do not add them.", this);
  note->setWordWrap(true);
  layout->addWidget(note);
  connect(_stream, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] { selectStream(); });
  connect(_summary, &QTableWidget::cellClicked, this, [this](int row, int) {
    _stream->setCurrentIndex(_stream->findData(_summary->item(row, 0)->data(Qt::UserRole)));
  });
  connect(_events->selectionModel(), &QItemSelectionModel::currentRowChanged, this,
          [this](const QModelIndex& row) { if (row.isValid()) focusEvent(row.row()); });
  connect(_longest, &QPushButton::clicked, this, [this] {
    _events->selectRow(_model->longest);
    _events->scrollTo(_model->index(_model->longest, 0));
    focusEvent(_model->longest);
  });
  connect(_full, &QPushButton::clicked, this, &ContinuityPanel::fullRange);
  connect(_csv, &QPushButton::clicked, this, [this] { save(false); });
  connect(_png, &QPushButton::clicked, this, [this] { save(true); });
}

void ContinuityPanel::setReport(const continuity::Report* report, const QString& path)
{
  const QSignalBlocker block(_stream);
  _report = report;
  _path = path;
  _stream->clear();
  _summary->setRowCount(0);
  _model->reset({});
  _chart->selected = nullptr;
  _chart->streams.clear();
  _chart->fileName = QFileInfo(path).fileName();
  Streams streams;
  if (report && !report->limited())
    for (const auto& entry : report->streams())
      streams.push_back(&entry.second);
  std::sort(streams.begin(), streams.end(), [](auto* a, auto* b) {
    if (a->imu != b->imu)
      return a->imu;
    return a->label.mid(3).toInt() < b->label.mid(3).toInt();
  });
  bool cameras = false;
  if (streams.size() > 1 && streams.front()->imu)
    _stream->addItem(allSensors, "**");
  for (auto* s : streams)
  {
    if (!s->imu && !cameras)
    {
      _stream->addItem("All cameras", "*");
      cameras = true;
    }
    _stream->addItem(s->label, s->topic);
    const int row = _summary->rowCount();
    _summary->insertRow(row);
    QStringList cells{s->label, QString::number(s->samples.size()), number(s->rate), number(s->p99, 3),
                      number(s->maximum, 3), QString::number(s->gaps), id(s->estimated),
                      s->missingText(), QString::number(s->duplicates), QString::number(s->resets),
                      QString::number(s->faults), QString::number(s->events.size()), s->counter};
    for (int col = 0; col < cells.size(); ++col)
    {
      auto* cell = new QTableWidgetItem(cells[col]);
      cell->setData(Qt::UserRole, s->topic);
      cell->setTextAlignment(Qt::AlignCenter);
      cell->setToolTip(QString("%1   ·   %2\nmono_ns %3/%4   ·   Sequence %5/%4\nShort %6   ·   %7 sequence gaps")
                       .arg(s->topic, s->clock).arg(s->monoCount).arg(s->samples.size()).arg(s->seqCount)
                       .arg(s->shortIntervals).arg(s->seqGaps));
      if (col == 11 && !s->events.empty())
        cell->setForeground(red);
      _summary->setItem(row, col, cell);
    }
  }
  _summary->setFixedHeight(_summary->horizontalHeader()->sizeHint().height() + 4 +
                           std::min(6, _summary->rowCount()) * _summary->verticalHeader()->defaultSectionSize());
  const bool active = !streams.empty();
  for (auto* widget : {static_cast<QWidget*>(_summary), static_cast<QWidget*>(_chart), static_cast<QWidget*>(_events)})
    widget->setVisible(active);
  _stream->setEnabled(active);
  for (auto* button : {_full, _csv, _png})
    button->setEnabled(active);
  _longest->setEnabled(false);
  if (!active)
  {
    if (!report)
      _status->clear();
    else
      _status->setText(report->limited() ? "Continuity unavailable: more than 2 million sensor messages or 256 streams."
                                         : "No /imu/data or /camN/image channels in this file.");
    return;
  }
  _chart->duration = std::max(.001, report->duration());
  _chart->range(0, _chart->duration);
  selectStream();
}

void ContinuityPanel::selectStream()
{
  const auto topic = _stream->currentData().toString();
  _chart->streams.clear();
  _chart->selected = nullptr;
  _summary->clearSelection();
  for (int row = 0; row < _summary->rowCount(); ++row)
  {
    const auto key = _summary->item(row, 0)->data(Qt::UserRole).toString();
    const auto& s = _report->streams().at(key);
    if (key == topic || topic == "**" || (topic == "*" && !s.imu))
      _chart->streams.push_back(&s);
    if (key == topic)
      _summary->selectRow(row);
  }
  _model->reset(_chart->streams);
  _longest->setEnabled(_model->longest >= 0);
  const double left = _chart->first, right = _chart->last;
  fullRange();
  _chart->range(left, right);
}

void ContinuityPanel::fullRange()
{
  _events->clearSelection();
  _events->setCurrentIndex({});
  _chart->selected = nullptr;
  _chart->range(0, _chart->duration);
  const auto& s = *_chart->streams.front();
  QString detail = QString("%1 events   ·   %2 s recorded").arg(_model->rowCount()).arg(number(_report->duration(), 3));
  if (_chart->streams.size() == 1)
    detail += QString("   ·   %1   ·   %2 short intervals").arg(s.clock).arg(s.shortIntervals);
  if (_chart->combined())
    detail += QString("   ·   IMU + %1 cameras   ·   Shared log time   ·   Reference rate per stream")
                  .arg(_chart->streams.size() - 1);
  else if (s.imu)
  {
    detail += QString("   ·   %1 suspect samples   ·   %2 invalid JSON").arg(s.suspect).arg(s.invalidJson);
    if (s.samples.size() < 2 || !std::isfinite(s.period))
      detail += "   ·   Insufficient positive intervals";
  }
  else
  {
    if (!_report->observes("/imu/data"))
      detail += "   ·   IMU unavailable";
    detail += "   ·   MCAP seq measures recorder order only";
  }
  _status->setText(detail);
}

void ContinuityPanel::focusEvent(int index)
{
  if (index < 0 || index >= _model->rowCount())
    return;
  const auto& row = _model->entries[index];
  const auto& e = *row.event;
  _chart->selected = &e;
  const double pad = std::max(.12, .9 * std::abs(e.end - e.start));
  _chart->range(std::min(e.start, e.end) - pad, std::max(e.start, e.end) + pad);
  _status->setText(QString("%1   ·   %2   ·   %3 → %4 s   ·   %5 ms   ·   %6")
                   .arg(row.stream->label, e.kinds, number(e.start, 6), number(e.end, 6), number(e.dt, 6),
                        row.stream->counter));
}

void ContinuityPanel::save(bool png)
{
  const auto ext = png ? QString(".png") : QString(".csv");
  const QFileInfo source(_path);
  const auto name = source.completeBaseName() + "-" + _stream->currentText().toLower().replace(' ', '_') + ext;
  auto path = QFileDialog::getSaveFileName(this, "Export continuity", source.dir().filePath(name),
                                            png ? "PNG image (*.png)" : "CSV events (*.csv)");
  if (path.isEmpty())
    return;
  if (!path.endsWith(ext, Qt::CaseInsensitive))
  {
    path += ext;
    if (QFileInfo::exists(path) && QMessageBox::question(this, "Replace export?", path + " already exists. Replace it?") != QMessageBox::Yes)
      return;
  }
  if (QFileInfo(path).canonicalFilePath() == source.canonicalFilePath() && source.exists())
  {
    QMessageBox::warning(this, "Export failed", "Choose a file separate from the recording.");
    return;
  }
  QSaveFile file(path);
  bool ok = file.open(QIODevice::WriteOnly);
  if (ok && png)
  {
    QImage image(2400, 2 * std::max(620, 110 + 112 * int(_chart->streams.size())), QImage::Format_RGB32);
    QPainter painter(&image);
    painter.scale(2, 2);
    _chart->draw(painter, image.width() / 2, image.height() / 2);
    painter.end();
    ok = image.save(&file, "PNG");
  }
  else if (ok)
  {
    QByteArray header("start_s,end_s,kinds,dt_ms,seq_before,seq_after,seq_missing,estimated_slots\n");
    if (_chart->combined() || !_chart->streams.front()->imu)
      header.prepend("topic,counter,");
    ok = file.write(header) == header.size();
    for (const auto& row : _model->entries)
    {
      const auto bytes = continuity::csvRow(*row.stream, *row.event, _chart->combined()).toUtf8();
      if (!ok || file.write(bytes) != bytes.size())
      {
        ok = false;
        break;
      }
    }
  }
  if (!ok || !file.commit())
    QMessageBox::warning(this, "Export failed", path + "\n" + file.errorString());
  else
    _status->setText("Saved " + path);
}
