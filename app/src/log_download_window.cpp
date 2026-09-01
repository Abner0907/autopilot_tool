#include "log_download_window.h"

#include "screen_scaling.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QTableWidget>
#include <QHeaderView>
#include <QPushButton>
#include <QLabel>
#include <QFileDialog>
#include <QDialog>
#include <QDialogButtonBox>
#include <QLineEdit>
#include <QMessageBox>
#include <QDateTime>
#include <QTimer>
#include <QDir>
#include <algorithm>
#include <cmath>

namespace
{
enum
{
  kColumnSelect = 0,
  kColumnId,
  kColumnDate,
  kColumnSize,
  kColumnStatus,
  kColumnCount
};
}  // namespace

LogDownloadWindow::LogDownloadWindow(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  setWindowTitle("PX4 Log Download");
  setWindowFlag(Qt::Window);
  // Desktop size, clamped to the screen if it does not fit (and kept
  // as-is if the screen cannot be measured) - see screen_scaling.h.
  ScreenScaling::applyPreferredSize(this, 800, 550);

  auto* layout = new QVBoxLayout(this);
  layout->addWidget(new QLabel("Download binary log files (.ulg) from the vehicle's onboard storage.", this));

  auto* buttonRow = new QHBoxLayout;
  _refreshButton = new QPushButton("Refresh", this);
  _refreshButton->setEnabled(_receiver->hasVehicle());
  connect(_refreshButton, &QPushButton::clicked, this, &LogDownloadWindow::onRefreshClicked);
  buttonRow->addWidget(_refreshButton);

  _downloadButton = new QPushButton("Download Selected...", this);
  _downloadButton->setEnabled(_receiver->hasVehicle());
  connect(_downloadButton, &QPushButton::clicked, this, &LogDownloadWindow::onDownloadClicked);
  buttonRow->addWidget(_downloadButton);

  _cancelButton = new QPushButton("Cancel Download", this);
  _cancelButton->setEnabled(false);
  connect(_cancelButton, &QPushButton::clicked, this, &LogDownloadWindow::onCancelClicked);
  buttonRow->addWidget(_cancelButton);

  buttonRow->addStretch();

  // Erasing wipes the vehicle's whole log storage and cannot be undone, so
  // it sits apart from the others, is coloured for it, and is the only
  // control here that asks before acting.
  _eraseButton = new QPushButton("Erase All Logs", this);
  _eraseButton->setEnabled(_receiver->hasVehicle());
  _eraseButton->setStyleSheet("QPushButton { background-color: #c62828; color: #ffffff; font-weight: bold; }"
                              "QPushButton:hover { background-color: #d63b3b; }"
                              "QPushButton:pressed { background-color: #a32020; }"
                              "QPushButton:disabled { background-color: #6b4141; color: #c8bcbc; }");
  _eraseButton->setToolTip("Delete every log on the vehicle's SD card. This cannot be undone -\n"
                           "download anything you want to keep first.");
  connect(_eraseButton, &QPushButton::clicked, this, &LogDownloadWindow::onEraseAllClicked);
  buttonRow->addWidget(_eraseButton);

  layout->addLayout(buttonRow);

  _statusLabel = new QLabel("Click Refresh to list logs.", this);
  layout->addWidget(_statusLabel);

  _table = new QTableWidget(0, kColumnCount, this);
  _table->setHorizontalHeaderLabels({ "", "ID", "Date", "Size", "Status" });
  _table->horizontalHeader()->setSectionResizeMode(kColumnSelect, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(kColumnId, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(kColumnDate, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(kColumnSize, QHeaderView::ResizeToContents);
  _table->horizontalHeader()->setSectionResizeMode(kColumnStatus, QHeaderView::Stretch);
  _table->verticalHeader()->setVisible(false);
  _table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  layout->addWidget(_table);

  connect(_receiver, &MavlinkReceiver::logEntryReceived, this, &LogDownloadWindow::onLogEntryReceived);
  connect(_receiver, &MavlinkReceiver::logDataReceived, this, &LogDownloadWindow::onLogDataReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, [this]() {
    _refreshButton->setEnabled(true);
    _downloadButton->setEnabled(true);
    _eraseButton->setEnabled(true);
  });

  auto* tickTimer = new QTimer(this);
  connect(tickTimer, &QTimer::timeout, this, &LogDownloadWindow::onTick);
  tickTimer->start(200);
}

QString LogDownloadWindow::formatSize(quint32 bytes)
{
  if (bytes >= 1024 * 1024)
  {
    return QString("%1 MB").arg(bytes / (1024.0 * 1024.0), 0, 'f', 2);
  }
  if (bytes >= 1024)
  {
    return QString("%1 KB").arg(bytes / 1024.0, 0, 'f', 1);
  }
  return QString("%1 B").arg(bytes);
}

QString LogDownloadWindow::formatDate(quint32 timeUtc)
{
  if (timeUtc == 0)
  {
    return "Unknown";
  }
  return QDateTime::fromSecsSinceEpoch(timeUtc, Qt::UTC).toString("yyyy-MM-dd HH:mm:ss");
}

void LogDownloadWindow::onRefreshClicked()
{
  _table->setRowCount(0);
  _entries.clear();
  _rowForId.clear();
  _hasExpectedLogCount = false;
  _expectedLogCount = 0;
  _statusLabel->setText("Requesting log list...");

  // Matches mavftp_gui.py: send LOG_REQUEST_END first, to make sure any
  // previous, half-finished log operation on the vehicle side is
  // terminated before asking for a fresh list.
  _receiver->requestLogEnd();
  _receiver->requestLogList();
}

void LogDownloadWindow::onLogEntryReceived(quint16 logId, quint32 size, quint32 timeUtc, quint16 numLogs,
                                            quint16 lastLogNum)
{
  Q_UNUSED(lastLogNum)

  if (numLogs > 0 && (!_hasExpectedLogCount || numLogs != _expectedLogCount))
  {
    _expectedLogCount = numLogs;
    _hasExpectedLogCount = true;
  }

  if (size == 0)
  {
    return;  // matches mavftp_gui.py: only log_size > 0 entries are kept
  }

  _entries[logId] = LogEntry{ size, timeUtc };
  updateRow(logId);

  _statusLabel->setText(_hasExpectedLogCount ? QString("Found %1/%2 logs").arg(_entries.size()).arg(_expectedLogCount)
                                              : QString("Found %1 logs").arg(_entries.size()));
}

int LogDownloadWindow::insertionRowForNewEntry(quint32 timeUtc) const
{
  // Newest first: unknown-time (0) entries always sort last, since there's
  // no way to know where they belong chronologically.
  int index = 0;
  for (int row = 0; row < _table->rowCount(); ++row)
  {
    const quint16 rowLogId = _table->item(row, kColumnId)->text().toUShort();
    const quint32 rowTimeUtc = _entries.value(rowLogId).timeUtc;

    const bool newGoesBeforeRow = (timeUtc != 0) && (timeUtc > rowTimeUtc);
    if (newGoesBeforeRow)
    {
      break;
    }
    ++index;
  }
  return index;
}

void LogDownloadWindow::updateRow(quint16 logId)
{
  const LogEntry& entry = _entries[logId];

  int row;
  auto it = _rowForId.find(logId);
  if (it == _rowForId.end())
  {
    row = insertionRowForNewEntry(entry.timeUtc);
    _table->insertRow(row);

    // Inserting a row shifts every row at or after it down by one - fix up
    // the id->row map before assigning this new row's own entry, so the
    // most-recently-added log doesn't end up silently mismatched with
    // another row's checkbox/status the next time it's touched.
    for (auto mapIt = _rowForId.begin(); mapIt != _rowForId.end(); ++mapIt)
    {
      if (mapIt.value() >= row)
      {
        ++mapIt.value();
      }
    }
    _rowForId.insert(logId, row);

    auto* selectItem = new QTableWidgetItem();
    selectItem->setFlags((selectItem->flags() | Qt::ItemIsUserCheckable) & ~Qt::ItemIsEditable);
    selectItem->setCheckState(Qt::Unchecked);
    _table->setItem(row, kColumnSelect, selectItem);

    auto* idItem = new QTableWidgetItem(QString::number(logId));
    idItem->setFlags(idItem->flags() & ~Qt::ItemIsEditable);
    _table->setItem(row, kColumnId, idItem);

    auto* dateItem = new QTableWidgetItem();
    dateItem->setFlags(dateItem->flags() & ~Qt::ItemIsEditable);
    _table->setItem(row, kColumnDate, dateItem);

    auto* sizeItem = new QTableWidgetItem();
    sizeItem->setFlags(sizeItem->flags() & ~Qt::ItemIsEditable);
    _table->setItem(row, kColumnSize, sizeItem);

    auto* statusItem = new QTableWidgetItem("Available");
    statusItem->setFlags(statusItem->flags() & ~Qt::ItemIsEditable);
    _table->setItem(row, kColumnStatus, statusItem);
  }
  else
  {
    row = it.value();
  }

  _table->item(row, kColumnDate)->setText(formatDate(entry.timeUtc));
  _table->item(row, kColumnSize)->setText(formatSize(entry.size));
}

void LogDownloadWindow::onDownloadClicked()
{
  if (_hasActiveDownload)
  {
    return;
  }

  QVector<quint16> selected;
  for (auto it = _rowForId.constBegin(); it != _rowForId.constEnd(); ++it)
  {
    if (_table->item(it.value(), kColumnSelect)->checkState() == Qt::Checked)
    {
      selected.append(it.key());
    }
  }
  std::sort(selected.begin(), selected.end());

  if (selected.isEmpty())
  {
    QMessageBox::warning(this, "No Selection", "Please select at least one log to download.");
    return;
  }

  const QString dir = QFileDialog::getExistingDirectory(this, "Select directory to save logs");
  if (dir.isEmpty())
  {
    return;
  }

  _saveDirectory = dir;
  _downloadQueue = selected;
  _cancelRequested = false;
  _cancelButton->setEnabled(true);
  startNextDownload();
}

void LogDownloadWindow::startNextDownload()
{
  if (_cancelRequested || _downloadQueue.isEmpty())
  {
    _hasActiveDownload = false;
    _cancelButton->setEnabled(false);
    _statusLabel->setText(_cancelRequested ? "Download cancelled." : "Download complete.");
    _downloadQueue.clear();
    return;
  }

  const quint16 logId = _downloadQueue.takeFirst();
  const LogEntry entry = _entries.value(logId);

  const QString filename =
      QString("log_%1_%2.ulg").arg(logId).arg(formatDate(entry.timeUtc)).replace(' ', '_').replace(':', '-');
  const QString filepath = QDir(_saveDirectory).filePath(filename);

  // DownloadState holds a QFile, which (like all QObjects) can't be
  // copy/move-assigned - so reset each field individually rather than
  // `_active = DownloadState{}`.
  if (_active.file.isOpen())
  {
    _active.file.close();
  }
  _active.logId = logId;
  _active.size = entry.size;
  _active.chunkStart = 0;
  _active.chunkBins.clear();
  _active.bytesReceived = 0;
  _active.bytesAtLastSample = 0;
  _active.lastSampleMs = 0;
  _active.lastDisplayMs = 0;
  _active.smoothedKBps = -1.0;
  _active.elapsedTimer.start();
  _active.file.setFileName(filepath);

  if (!_active.file.open(QIODevice::ReadWrite | QIODevice::Truncate) || !_active.file.resize(entry.size))
  {
    if (_rowForId.contains(logId))
    {
      _table->item(_rowForId[logId], kColumnStatus)->setText("Error: could not create file");
    }
    startNextDownload();  // move on to the next queued log
    return;
  }

  if (_rowForId.contains(logId))
  {
    _table->item(_rowForId[logId], kColumnStatus)->setText("Downloading... 0%");
  }
  _statusLabel->setText(QString("Downloading log %1 (%2)...").arg(logId).arg(formatSize(entry.size)));

  _hasActiveDownload = true;
  requestCurrentChunk();
}

void LogDownloadWindow::requestCurrentChunk()
{
  const quint32 remaining = _active.size - _active.chunkStart;
  const quint32 requestSize = std::min(kChunkSize, remaining);
  const quint32 binCount = (requestSize + kLogDataLen - 1) / kLogDataLen;

  _active.chunkBins.fill(false, binCount);
  _active.lastProgressTimer.start();

  _receiver->requestLogData(_active.logId, _active.chunkStart, requestSize);
}

void LogDownloadWindow::onLogDataReceived(quint16 logId, quint32 offset, const QByteArray& data)
{
  if (!_hasActiveDownload || logId != _active.logId || data.isEmpty())
  {
    return;
  }
  if (offset < _active.chunkStart || offset >= _active.chunkStart + kChunkSize)
  {
    return;  // not part of the chunk we're currently requesting
  }

  const quint32 binIndex = (offset - _active.chunkStart) / kLogDataLen;
  if (binIndex >= static_cast<quint32>(_active.chunkBins.size()) || _active.chunkBins[binIndex])
  {
    return;  // out of range or a duplicate we've already written
  }

  _active.file.seek(offset);
  _active.file.write(data);
  _active.chunkBins[binIndex] = true;
  _active.bytesReceived += data.size();
  _active.lastProgressTimer.start();

  // Percent/speed status text is updated from onTick (see
  // updateSpeedAndStatus), not per-packet here - the rate estimate needs a
  // fixed sampling cadence, and the status column would otherwise be
  // rewritten on every ~90-byte LOG_DATA packet.

  const bool chunkComplete = std::all_of(_active.chunkBins.begin(), _active.chunkBins.end(), [](bool b) { return b; });
  if (chunkComplete)
  {
    if (_active.chunkStart + kChunkSize < _active.size)
    {
      _active.chunkStart += kChunkSize;
      requestCurrentChunk();
    }
    else
    {
      finishCurrentDownload(true);
    }
  }
}

void LogDownloadWindow::onTick()
{
  if (!_hasActiveDownload)
  {
    return;
  }

  if (_cancelRequested)
  {
    finishCurrentDownload(false);
    return;
  }

  if (_active.lastProgressTimer.elapsed() > kStallTimeoutMs)
  {
    // Stalled: re-request just the missing sub-range of the current chunk
    // (not the whole chunk), matching mavftp_gui.py's stall-recovery logic.
    int startBin = -1;
    for (int i = 0; i < _active.chunkBins.size(); ++i)
    {
      if (!_active.chunkBins[i])
      {
        startBin = i;
        break;
      }
    }
    if (startBin < 0)
    {
      _active.lastProgressTimer.start();
      return;  // nothing missing after all (shouldn't normally happen)
    }
    int endBin = _active.chunkBins.size();
    for (int i = startBin + 1; i < _active.chunkBins.size(); ++i)
    {
      if (_active.chunkBins[i])
      {
        endBin = i;
        break;
      }
    }

    const quint32 offset = _active.chunkStart + startBin * kLogDataLen;
    const quint32 remaining = _active.size - offset;
    const quint32 length = std::min<quint32>((endBin - startBin) * kLogDataLen, remaining);

    _receiver->requestLogData(_active.logId, offset, length);
    _active.lastProgressTimer.start();
  }

  updateSpeedAndStatus();
}

// LOG_DATA arrives in bursts: a chunk request is answered by a stream of
// ~90-byte packets, then nothing until the next chunk is requested (or a
// stall re-request fires). Metering a short window in isolation therefore
// alternates between "burst rate" and "zero", which is what made the
// displayed figure swing back and forth. Instead the rate is sampled on a
// fixed 200ms cadence off one free-running clock (no gaps, no overlaps) and
// fed through an exponential moving average with a 3s time constant, so the
// number shown is a stable estimate of the sustained throughput regardless of
// how the packets happen to clump.
void LogDownloadWindow::updateSpeedAndStatus()
{
  const qint64 nowMs = _active.elapsedTimer.elapsed();

  const qint64 sampleMs = nowMs - _active.lastSampleMs;
  if (sampleMs >= kSpeedSampleMs)
  {
    const quint32 bytesInSample = _active.bytesReceived - _active.bytesAtLastSample;
    const double sampleKBps = (bytesInSample / 1024.0) / (sampleMs / 1000.0);

    if (_active.smoothedKBps < 0.0)
    {
      _active.smoothedKBps = sampleKBps;
    }
    else
    {
      // Time-aware alpha, so a late tick still weights the sample correctly.
      const double alpha = 1.0 - std::exp(-(sampleMs / 1000.0) / kSpeedTauSec);
      _active.smoothedKBps += alpha * (sampleKBps - _active.smoothedKBps);
    }

    _active.bytesAtLastSample = _active.bytesReceived;
    _active.lastSampleMs = nowMs;
  }

  if (nowMs - _active.lastDisplayMs < kSpeedDisplayMs || !_rowForId.contains(_active.logId))
  {
    return;
  }
  _active.lastDisplayMs = nowMs;

  const double speedKBps = std::max(0.0, _active.smoothedKBps);
  const int percent = _active.size > 0 ? static_cast<int>((_active.bytesReceived * 100ull) / _active.size) : 100;

  _table->item(_rowForId[_active.logId], kColumnStatus)
      ->setText(QString("Downloading... %1% - %2 KB/s").arg(percent).arg(speedKBps, 0, 'f', 1));
}

void LogDownloadWindow::finishCurrentDownload(bool success)
{
  const quint16 logId = _active.logId;
  _active.file.close();

  if (!success)
  {
    _active.file.remove();  // don't leave a partial file behind
  }

  if (_rowForId.contains(logId))
  {
    _table->item(_rowForId[logId], kColumnStatus)
        ->setText(success ? "Downloaded" : (_cancelRequested ? "Cancelled" : "Error"));
    if (success)
    {
      _table->item(_rowForId[logId], kColumnSelect)->setCheckState(Qt::Unchecked);
    }
  }

  _hasActiveDownload = false;
  startNextDownload();
}

void LogDownloadWindow::onCancelClicked()
{
  _cancelRequested = true;
}

void LogDownloadWindow::onEraseAllClicked()
{
  if (_hasActiveDownload)
  {
    QMessageBox::information(this, "Download in progress",
                             "Wait for the download to finish (or cancel it) before erasing the logs.");
    return;
  }

  // Typed rather than clicked: a plain Yes/No box is the kind of dialog
  // that gets dismissed without being read, and what is behind this one -
  // every flight the vehicle has recorded - does not come back.
  //
  // Built by hand rather than through QInputDialog::getText() so the
  // warning can carry the same red the button does, and so OK stays
  // disabled until the word is actually typed.
  const int logCount = _entries.size();
  const QString what = logCount > 0 ? QString("all %1 logs listed here").arg(logCount) : QString("every log");

  QDialog dialog(this);
  dialog.setWindowTitle("Erase All Logs");
  auto* dialogLayout = new QVBoxLayout(&dialog);

  auto* warning = new QLabel(&dialog);
  warning->setTextFormat(Qt::RichText);
  warning->setText(QString("This deletes %1 from the vehicle's SD card.<br><br>"
                           "<span style=\"color:#c62828; font-weight:bold;\">The logs are gone for good</span> - "
                           "there is no undo, and the vehicle keeps no copy.<br>"
                           "Anything you still want should be downloaded first.<br><br>"
                           "Type <span style=\"color:#c62828; font-weight:bold;\">yes</span> to confirm:")
                       .arg(what));
  dialogLayout->addWidget(warning);

  auto* confirmEdit = new QLineEdit(&dialog);
  dialogLayout->addWidget(confirmEdit);

  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  buttons->button(QDialogButtonBox::Ok)->setText("Erase");
  buttons->button(QDialogButtonBox::Ok)->setEnabled(false);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  connect(confirmEdit, &QLineEdit::textChanged, buttons, [buttons](const QString& text) {
    buttons->button(QDialogButtonBox::Ok)->setEnabled(text.trimmed().compare("yes", Qt::CaseInsensitive) == 0);
  });
  dialogLayout->addWidget(buttons);

  if (dialog.exec() != QDialog::Accepted ||
      confirmEdit->text().trimmed().compare("yes", Qt::CaseInsensitive) != 0)
  {
    _statusLabel->setText("Erase cancelled - nothing was deleted.");
    return;
  }

  // LOG_ERASE is not acknowledged, so the list is simply asked for again:
  // an empty list is what confirms the erase went through. Erasing a full
  // card takes the vehicle a moment, hence the delay before refreshing.
  _receiver->eraseAllLogs();
  _statusLabel->setText("Erase requested - waiting for the vehicle, then refreshing the list...");
  _eraseButton->setEnabled(false);
  QTimer::singleShot(3000, this, [this]() {
    _eraseButton->setEnabled(_receiver->hasVehicle());
    onRefreshClicked();
  });
}
