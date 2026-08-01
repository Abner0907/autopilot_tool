#include "ulog_viewer_window.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QTabWidget>
#include <QTableWidget>
#include <QHeaderView>
#include <QPushButton>
#include <QLabel>
#include <QLineEdit>
#include <QFileDialog>
#include <QMessageBox>
#include <QFile>
#include <QFileInfo>

namespace
{
enum
{
  kLogColumnTime = 0,
  kLogColumnLevel,
  kLogColumnMessage,
};

// ULog LOGGING level bytes are syslog levels (0=EMERG .. 7=DEBUG); see
// ulog_message_logging_s::log_level in ulog_messages.h.
QString logLevelName(char level)
{
  switch (level)
  {
    case '0': return "EMERGENCY";
    case '1': return "ALERT";
    case '2': return "CRITICAL";
    case '3': return "ERROR";
    case '4': return "WARNING";
    case '5': return "NOTICE";
    case '6': return "INFO";
    case '7': return "DEBUG";
    default: return QString("LEVEL %1").arg(static_cast<int>(level));
  }
}
}  // namespace

ULogViewerWindow::ULogViewerWindow(QWidget* parent) : QWidget(parent)
{
  setWindowTitle("ULog Viewer");
  setWindowFlag(Qt::Window);
  resize(900, 600);

  auto* outerLayout = new QVBoxLayout(this);

  auto* topRow = new QHBoxLayout;
  _openButton = new QPushButton("Open .ulg File...", this);
  connect(_openButton, &QPushButton::clicked, this, &ULogViewerWindow::onOpenFileClicked);
  topRow->addWidget(_openButton);
  _fileLabel = new QLabel("No file loaded.", this);
  topRow->addWidget(_fileLabel, /*stretch=*/1);
  outerLayout->addLayout(topRow);

  auto* tabs = new QTabWidget(this);
  outerLayout->addWidget(tabs, /*stretch=*/1);

  // --- Info tab (ULog INFO key/value properties, e.g. vehicle type,
  // firmware version, flight duration) ---
  auto* infoTab = new QWidget(tabs);
  auto* infoTabLayout = new QVBoxLayout(infoTab);
  _infoTable = new QTableWidget(0, 2, infoTab);
  _infoTable->setHorizontalHeaderLabels({ "Key", "Value" });
  _infoTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  _infoTable->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  _infoTable->verticalHeader()->setVisible(false);
  _infoTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
  infoTabLayout->addWidget(_infoTable);
  tabs->addTab(infoTab, "Info");

  // --- Message Logs tab (LOGGING messages logged during the flight) ---
  auto* logsTab = new QWidget(tabs);
  auto* logsTabLayout = new QVBoxLayout(logsTab);
  _logSearch = new QLineEdit(logsTab);
  _logSearch->setPlaceholderText("Search messages...");
  connect(_logSearch, &QLineEdit::textChanged, this, &ULogViewerWindow::onLogSearchChanged);
  logsTabLayout->addWidget(_logSearch);

  _logTable = new QTableWidget(0, 3, logsTab);
  _logTable->setHorizontalHeaderLabels({ "Time (s)", "Level", "Message" });
  _logTable->horizontalHeader()->setSectionResizeMode(kLogColumnTime, QHeaderView::ResizeToContents);
  _logTable->horizontalHeader()->setSectionResizeMode(kLogColumnLevel, QHeaderView::ResizeToContents);
  _logTable->horizontalHeader()->setSectionResizeMode(kLogColumnMessage, QHeaderView::Stretch);
  _logTable->verticalHeader()->setVisible(false);
  _logTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
  logsTabLayout->addWidget(_logTable);
  tabs->addTab(logsTab, "Message Logs");
}

void ULogViewerWindow::onOpenFileClicked()
{
  const QString path = QFileDialog::getOpenFileName(this, "Open ULog file", QString(), "ULog files (*.ulg)");
  if (path.isEmpty())
  {
    return;
  }
  loadFile(path);
}

void ULogViewerWindow::loadFile(const QString& path)
{
  QFile file(path);
  if (!file.open(QIODevice::ReadOnly))
  {
    QMessageBox::warning(this, "Open Failed", "Could not open file:\n" + path);
    return;
  }
  const QByteArray bytes = file.readAll();

  _fileBytes.assign(bytes.begin(), bytes.end());
  _infoTable->setRowCount(0);
  _logTable->setRowCount(0);

  try
  {
    ULogParser::DataStream stream(_fileBytes.data(), _fileBytes.size());
    _parser = std::make_unique<ULogParser>(stream, /*parseData=*/false);
  }
  catch (const std::exception& e)
  {
    _parser.reset();
    _fileBytes.clear();
    QMessageBox::warning(this, "Parse Failed", QString("Failed to parse ULog file:\n%1").arg(e.what()));
    _fileLabel->setText("No file loaded.");
    return;
  }

  _fileLabel->setText(QFileInfo(path).fileName());
  populateInfo();
  populateLogs();
}

void ULogViewerWindow::populateInfo()
{
  if (!_parser)
  {
    return;
  }

  const auto& info = _parser->info();
  _infoTable->setRowCount(static_cast<int>(info.size()));

  int row = 0;
  for (const auto& [key, value] : info)
  {
    auto* keyItem = new QTableWidgetItem(QString::fromStdString(key));
    keyItem->setFlags(keyItem->flags() & ~Qt::ItemIsEditable);
    _infoTable->setItem(row, 0, keyItem);

    auto* valueItem = new QTableWidgetItem(QString::fromStdString(value));
    valueItem->setFlags(valueItem->flags() & ~Qt::ItemIsEditable);
    _infoTable->setItem(row, 1, valueItem);
    ++row;
  }
}

void ULogViewerWindow::populateLogs()
{
  if (!_parser)
  {
    return;
  }

  const auto& logs = _parser->logs();
  _logTable->setRowCount(static_cast<int>(logs.size()));

  for (int row = 0; row < static_cast<int>(logs.size()); ++row)
  {
    const ULogParser::MessageLog& log = logs[static_cast<size_t>(row)];

    auto* timeItem = new QTableWidgetItem(QString::number(log.timestamp / 1e6, 'f', 3));
    timeItem->setFlags(timeItem->flags() & ~Qt::ItemIsEditable);
    _logTable->setItem(row, kLogColumnTime, timeItem);

    auto* levelItem = new QTableWidgetItem(logLevelName(log.level));
    levelItem->setFlags(levelItem->flags() & ~Qt::ItemIsEditable);
    _logTable->setItem(row, kLogColumnLevel, levelItem);

    auto* messageItem = new QTableWidgetItem(QString::fromStdString(log.message));
    messageItem->setFlags(messageItem->flags() & ~Qt::ItemIsEditable);
    _logTable->setItem(row, kLogColumnMessage, messageItem);
  }
}

void ULogViewerWindow::onLogSearchChanged(const QString& text)
{
  applyLogFilter(text);
}

void ULogViewerWindow::applyLogFilter(const QString& text)
{
  const QString needle = text.trimmed().toLower();

  for (int row = 0; row < _logTable->rowCount(); ++row)
  {
    const bool matches = needle.isEmpty() || _logTable->item(row, kLogColumnMessage)->text().toLower().contains(needle) ||
                          _logTable->item(row, kLogColumnLevel)->text().toLower().contains(needle);
    _logTable->setRowHidden(row, !matches);
  }
}
