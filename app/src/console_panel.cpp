#include "console_panel.h"

#include <QEvent>
#include <QFont>
#include <QKeyEvent>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QRegularExpression>
#include <QScrollBar>
#include <QTextCursor>
#include <QVBoxLayout>

ConsolePanel::ConsolePanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);

  _output = new QPlainTextEdit(this);
  _output->setReadOnly(true);
  _output->setMaximumBlockCount(2000);
  _output->setPlaceholderText("MAVLink shell console (SERIAL_CONTROL)...");
  _output->setMinimumHeight(150);
  QFont mono("monospace");
  mono.setStyleHint(QFont::TypeWriter);
  _output->setFont(mono);
  layout->addWidget(_output);

  _input = new QLineEdit(this);
  _input->setPlaceholderText("Enter shell command and press Enter...");
  _input->setEnabled(_receiver->hasVehicle());
  _input->installEventFilter(this);
  layout->addWidget(_input);

  connect(_input, &QLineEdit::returnPressed, this, &ConsolePanel::onReturnPressed);
  connect(_receiver, &MavlinkReceiver::consoleDataReceived, this, &ConsolePanel::onConsoleDataReceived);
  connect(_receiver, &MavlinkReceiver::vehicleDiscovered, this, &ConsolePanel::onVehicleDiscovered);
}

QString ConsolePanel::stripAnsiCodes(const QString& text)
{
  static const QRegularExpression ansiEscape("\x1B\\[[0-9;]*[a-zA-Z]");
  QString result = text;
  result.remove(ansiEscape);
  return result;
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

  auto* cursor = new QTextCursor(_output->document());
  cursor->movePosition(QTextCursor::End);
  cursor->insertText(text);
  delete cursor;
  _output->verticalScrollBar()->setValue(_output->verticalScrollBar()->maximum());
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

  _receiver->sendConsoleCommand(command + "\n");
  _input->clear();
}

void ConsolePanel::onVehicleDiscovered()
{
  _input->setEnabled(true);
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
