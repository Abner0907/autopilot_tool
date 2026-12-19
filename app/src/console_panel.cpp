#include "console_panel.h"

#include "screen_scaling.h"

#include <QEvent>
#include <QFont>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollBar>
#include <QTextCursor>
#include <QTimer>
#include <QVBoxLayout>

namespace
{
// Device path used by all tap_esc_config invocations in mavftp_gui.py's
// quick commands - hardcoded there too, so kept the same here.
constexpr const char* kEscStopCommand = "tap_esc stop";
}  // namespace

ConsolePanel::ConsolePanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(8);

  _output = new QPlainTextEdit(this);
  _output->setObjectName("shellOutput");
  _output->setReadOnly(true);
  _output->setMaximumBlockCount(2000);
  _output->setPlaceholderText("MAVLink shell console (SERIAL_CONTROL)...");
  _output->setMinimumHeight(ScreenScaling::scaled(110));
  QFont mono("monospace");
  mono.setStyleHint(QFont::TypeWriter);
  mono.setPixelSize(11);
  _output->setFont(mono);
  layout->addWidget(_output, /*stretch=*/1);

  auto* inputRow = new QHBoxLayout;
  inputRow->setContentsMargins(0, 0, 0, 0);
  inputRow->setSpacing(8);
  _input = new QLineEdit(this);
  _input->setFont(mono);
  _input->setPlaceholderText("Enter shell command and press Enter...");
  _input->setEnabled(_receiver->hasVehicle());
  _input->installEventFilter(this);
  inputRow->addWidget(_input, /*stretch=*/1);

  // Clearing the transcript is a local view operation, so unlike the input
  // it stays usable with no vehicle connected.
  auto* clearButton = new QPushButton("Clear", this);
  clearButton->setCursor(Qt::PointingHandCursor);
  clearButton->setToolTip("Clear the console output");
  connect(clearButton, &QPushButton::clicked, this, [this]() { _output->clear(); });
  inputRow->addWidget(clearButton);
  layout->addLayout(inputRow);

  auto* quickLabel = new QLabel("Quick Commands:", this);
  quickLabel->setStyleSheet("font-weight: 700; font-size: 12px;");
  layout->addWidget(quickLabel);

  auto* grid = new QGridLayout;
  grid->setContentsMargins(0, 0, 0, 0);
  grid->setHorizontalSpacing(6);
  grid->setVerticalSpacing(6);
  addQuickCommandButton(grid, 0, 0, "Bootloader Update", "bl_update /etc/extras/bootloader.bin");
  auto* paramResetButton = addQuickCommandButton(grid, 0, 1, "Parameter Reset", QString());
  paramResetButton->setToolTip("param reset_all");
  auto* escIdConfigButton = addQuickCommandButton(grid, 0, 2, "ESC ID Config", QString());
  auto* escVersionButton = addQuickCommandButton(grid, 0, 3, "ESC Version", QString());

  auto* escUpdateButton = addQuickCommandButton(grid, 1, 0, "ESC Update", QString());
  addQuickCommandButton(grid, 1, 1, "ESC Stop", kEscStopCommand);
  addQuickCommandButton(grid, 1, 2, "Ver All", "ver all");
  addQuickCommandButton(grid, 1, 3, "Dmesg", "dmesg");

  addQuickCommandButton(grid, 2, 0, "Sensors Status", "sensors status");
  addQuickCommandButton(grid, 2, 1, "Gps Status", "gps status");
  addQuickCommandButton(grid, 2, 2, "Sdcard Speeds", "sd_bench -r 10");
  addQuickCommandButton(grid, 2, 3, "Check Memory", "df -h");

  addQuickCommandButton(grid, 3, 0, "Px4io Status", "px4io status");
  auto* gpsVersionButton = addQuickCommandButton(grid, 3, 1, "Gps Version", QString());
  layout->addLayout(grid);

  // Parameter Reset wipes all vehicle parameters to defaults, so require
  // three explicit confirmations (defaulting to Cancel each time) before
  // sending `param reset_all`.
  connect(paramResetButton, &QPushButton::clicked, this, [this]() {
    const QString prompts[3] = {
      QStringLiteral("Warning: Executing \"param reset_all\" will reset ALL vehicle parameters to defaults, and all "
                     "current parameters and calibrations will be lost.\n\n"
                     "Are you sure you want to continue? (Confirmation 1 of 3)"),
      QStringLiteral("Second Confirmation: Parameter reset cannot be undone. All existing vehicle parameters will be "
                     "permanently lost and reset.\n\n"
                     "Do you still want to reset all parameters? (Confirmation 2 of 3)"),
      QStringLiteral("Final Confirmation: Clicking Yes will immediately send \"param reset_all\" to the vehicle and "
                     "lose all current parameters.\n\n"
                     "Confirm final execution? (Confirmation 3 of 3)"),
    };

    for (int step = 0; step < 3; ++step)
    {
      const QMessageBox::StandardButton reply = QMessageBox::warning(
          this, QStringLiteral("Parameter Reset Confirmation (%1/3)").arg(step + 1), prompts[step],
          QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
      if (reply != QMessageBox::Yes)
      {
        return;
      }
    }

    sendCommand("param reset_all");
  });

  // Same command as "Gps Status", but only its "u-blox firmware version"/
  // "u-blox protocol version" lines are worth surfacing on their own.
  connect(gpsVersionButton, &QPushButton::clicked, this, [this]() {
    sendFilteredCommand("gps status", { "firmware version", "protocol version" });
  });

  // ESC ID Config/Version/Update need the ESC bus stopped first - matches
  // esc_id_config_sequence/check_version_sequence/update_esc_sequence.
  connect(escIdConfigButton, &QPushButton::clicked, this, [this, escIdConfigButton]() {
    sendEscStopThenCommand(escIdConfigButton, "tap_esc_config identify -d /dev/ttyS4 -n 4", "Configuring ESC IDs");
  });
  connect(escVersionButton, &QPushButton::clicked, this, [this, escVersionButton]() {
    sendEscStopThenCommand(escVersionButton, "tap_esc_config log_versions -d /dev/ttyS4 -n 4",
                            "Checking ESC versions");
  });
  connect(escUpdateButton, &QPushButton::clicked, this, [this, escUpdateButton]() {
    sendEscStopThenCommand(escUpdateButton, "tap_esc_config upload SDCARD -d /dev/ttyS4 -n 4",
                            "Starting ESC update");
  });

  connect(_input, &QLineEdit::returnPressed, this, &ConsolePanel::onReturnPressed);
  connect(_receiver, &MavlinkReceiver::consoleDataReceived, this, &ConsolePanel::onConsoleDataReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &ConsolePanel::onVehicleDiscovered);
}

QPushButton* ConsolePanel::addQuickCommandButton(QGridLayout* grid, int row, int column, const QString& label,
                                                  const QString& command)
{
  auto* button = new QPushButton(label, this);
  button->setObjectName("quickCmd");
  button->setCursor(Qt::PointingHandCursor);
  button->setEnabled(_receiver->hasVehicle());
  if (!command.isEmpty())
  {
    button->setToolTip(command);
  }
  grid->addWidget(button, row, column);
  _quickCommandButtons.append(button);

  if (!command.isEmpty())
  {
    connect(button, &QPushButton::clicked, this, [this, command]() { sendCommand(command); });
  }

  return button;
}

QString ConsolePanel::stripAnsiCodes(const QString& text)
{
  static const QRegularExpression ansiEscape("\x1B\\[[0-9;]*[a-zA-Z]");
  QString result = text;
  result.remove(ansiEscape);
  return result;
}

void ConsolePanel::appendLocalMessage(const QString& text)
{
  auto* cursor = new QTextCursor(_output->document());
  cursor->movePosition(QTextCursor::End);
  cursor->insertHtml(QString("<span style=\"color:#808080\">[tool] %1</span><br>").arg(text.toHtmlEscaped()));
  delete cursor;
  _output->verticalScrollBar()->setValue(_output->verticalScrollBar()->maximum());
}

void ConsolePanel::sendCommand(const QString& command)
{
  _filteringOutput = false;
  _receiver->sendConsoleCommand(command + "\n");
}

void ConsolePanel::sendFilteredCommand(const QString& command, const QStringList& lineFilters)
{
  _filteringOutput = true;
  _filterPatterns = lineFilters;
  _filterLineBuffer.clear();
  appendLocalMessage(QString("Running \"%1\" (showing matching lines only)...").arg(command));
  _receiver->sendConsoleCommand(command + "\n");
}

void ConsolePanel::sendEscStopThenCommand(QPushButton* button, const QString& followUpCommand,
                                           const QString& stepDescription)
{
  button->setEnabled(false);

  appendLocalMessage("Step 1: Stopping ESC...");
  sendCommand(kEscStopCommand);

  // Matches the 2-second gap in mavftp_gui.py's *_sequence() methods
  // between "tap_esc stop" and the follow-up tap_esc_config command.
  QTimer::singleShot(2000, this, [this, button, followUpCommand, stepDescription]() {
    appendLocalMessage(QString("Step 2: %1...").arg(stepDescription));
    sendCommand(followUpCommand);
    button->setEnabled(true);
  });
}

void ConsolePanel::onConsoleDataReceived(const QByteArray& data)
{
  // Output is appended as received rather than reassembled into exact
  // lines/cursor positions like MAVLinkConsoleController's ANSI state
  // machine - QPlainTextEdit's insertPlainText at the end handles partial
  // lines and '\n' naturally, just without cursor-addressed redraw support.
  const QString text = stripAnsiCodes(QString::fromUtf8(data));
  if (text.isEmpty())
  {
    return;
  }

  if (!_filteringOutput)
  {
    auto* cursor = new QTextCursor(_output->document());
    cursor->movePosition(QTextCursor::End);
    cursor->insertText(text);
    delete cursor;
    _output->verticalScrollBar()->setValue(_output->verticalScrollBar()->maximum());
    return;
  }

  // Filtering mode: SERIAL_CONTROL data arrives in arbitrary-sized chunks,
  // not aligned to line boundaries, so buffer until each '\n' completes a
  // line and only relay lines matching one of _filterPatterns.
  _filterLineBuffer += text;
  int newlineIndex;
  while ((newlineIndex = _filterLineBuffer.indexOf('\n')) >= 0)
  {
    const QString line = _filterLineBuffer.left(newlineIndex);
    _filterLineBuffer.remove(0, newlineIndex + 1);

    for (const QString& pattern : _filterPatterns)
    {
      if (line.contains(pattern, Qt::CaseInsensitive))
      {
        auto* cursor = new QTextCursor(_output->document());
        cursor->movePosition(QTextCursor::End);
        cursor->insertText(line.trimmed() + "\n");
        delete cursor;
        _output->verticalScrollBar()->setValue(_output->verticalScrollBar()->maximum());
        break;
      }
    }
  }
}

void ConsolePanel::onReturnPressed()
{
  const QString command = _input->text();
  if (command.isEmpty())
  {
    return;
  }

  _history.append(command);
  _historyIndex = _history.size();

  sendCommand(command);
  _input->clear();
}

void ConsolePanel::onVehicleDiscovered()
{
  _input->setEnabled(true);
  for (QPushButton* button : _quickCommandButtons)
  {
    button->setEnabled(true);
  }
}

bool ConsolePanel::eventFilter(QObject* watched, QEvent* event)
{
  if (watched == _input && event->type() == QEvent::KeyPress)
  {
    auto* keyEvent = static_cast<QKeyEvent*>(event);
    if (keyEvent->key() == Qt::Key_Up)
    {
      if (_historyIndex > 0)
      {
        --_historyIndex;
        _input->setText(_history.at(_historyIndex));
      }
      return true;
    }
    if (keyEvent->key() == Qt::Key_Down)
    {
      if (_historyIndex < _history.size() - 1)
      {
        ++_historyIndex;
        _input->setText(_history.at(_historyIndex));
      }
      else
      {
        _historyIndex = _history.size();
        _input->clear();
      }
      return true;
    }
  }
  return QWidget::eventFilter(watched, event);
}
