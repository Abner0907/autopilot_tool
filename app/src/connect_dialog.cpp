#include "connect_dialog.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QHostInfo>
#include <QSerialPortInfo>
#include <QSettings>
#include <QIntValidator>
#include <QSpinBox>
#include <QStackedWidget>
#include <QVBoxLayout>
#include <QWidget>

#include "serial_link.h"
#include "screen_scaling.h"
#include "udp_link.h"
#include "tcp_link.h"
#include <QLineEdit>

ConnectDialog::ConnectDialog(QWidget* parent) : QDialog(parent)
{
  setWindowTitle("Connect to MAVLink");

  auto* mainLayout = new QVBoxLayout(this);

  _typeCombo = new QComboBox(this);
  _typeCombo->addItem("Serial");
  _typeCombo->addItem("UDP");
  _typeCombo->addItem("TCP");

  auto* typeForm = new QFormLayout;
  typeForm->addRow("Connection type:", _typeCombo);
  mainLayout->addLayout(typeForm);

  _stack = new QStackedWidget(this);

  // --- Serial page ---
  auto* serialPage = new QWidget(this);
  auto* serialForm = new QFormLayout(serialPage);
  _portCombo = new QComboBox(serialPage);
  _portCombo->setEditable(true);
  auto* refreshButton = new QPushButton("Refresh", serialPage);
  connect(refreshButton, &QPushButton::clicked, this, &ConnectDialog::refreshSerialPorts);
  serialForm->addRow("Port:", _portCombo);
  serialForm->addRow("", refreshButton);

  // Editable so an uncommon rate can still be typed in; the list covers the
  // standard ones. QIntValidator keeps typed values in the range the spin box
  // used to enforce.
  _baudCombo = new QComboBox(serialPage);
  _baudCombo->setEditable(true);
  _baudCombo->setInsertPolicy(QComboBox::NoInsert);
  _baudCombo->setValidator(new QIntValidator(300, 3000000, _baudCombo));
  for (int baud : {9600, 14400, 19200, 28800, 38400, 57600, 115200, 230400, 460800, 921600})
  {
    _baudCombo->addItem(QString::number(baud), baud);
  }
  _baudCombo->setCurrentText("57600");
  serialForm->addRow("Baud rate:", _baudCombo);

  _stack->addWidget(serialPage);

  // --- UDP page ---
  auto* udpPage = new QWidget(this);
  auto* udpForm = new QFormLayout(udpPage);
  _udpLocalAddressEdit = new QLineEdit(udpPage);
  _udpLocalAddressEdit->setPlaceholderText("0.0.0.0");
  _udpLocalAddressEdit->setText("0.0.0.0");
  _udpLocalPortSpin = new QSpinBox(udpPage);
  // 0 keeps the previous behaviour: let the OS pick a free source port.
  _udpLocalPortSpin->setRange(0, 65535);
  _udpLocalPortSpin->setValue(0);
  _udpLocalPortSpin->setSpecialValueText("Any");
  udpForm->addRow("Local Address:", _udpLocalAddressEdit);
  udpForm->addRow("Local Port:", _udpLocalPortSpin);

  _udpPortSpin = new QSpinBox(udpPage);
  _udpAddressEdit = new QLineEdit(udpPage);
  _udpAddressEdit->setPlaceholderText("192.168.2.110");
  _udpAddressEdit->setText("192.168.2.110");
  _udpPortSpin->setRange(1, 65535);
  _udpPortSpin->setValue(14520);
  udpForm->addRow("Target Address:", _udpAddressEdit);
  udpForm->addRow("Target Port:", _udpPortSpin);
  udpForm->addRow(new QLabel("Binds the local address/port (0.0.0.0 and \"Any\"\n"
                              "let the system choose) and sends MAVLink UDP\n"
                              "packets to the target address and port.",
                              udpPage));

  _stack->addWidget(udpPage);

  // --- TCP page ---
  // A TCP client: it connects out to a target host and port (the OS picks
  // the source port), so unlike UDP there is no local side to bind.
  auto* tcpPage = new QWidget(this);
  auto* tcpForm = new QFormLayout(tcpPage);
  _tcpLocalAddressEdit = new QLineEdit(tcpPage);
  _tcpLocalAddressEdit->setPlaceholderText("0.0.0.0");
  _tcpLocalAddressEdit->setText("0.0.0.0");
  _tcpLocalPortSpin = new QSpinBox(tcpPage);
  _tcpLocalPortSpin->setRange(0, 65535);
  _tcpLocalPortSpin->setValue(0);
  _tcpLocalPortSpin->setSpecialValueText("Any");
  tcpForm->addRow("Local Address:", _tcpLocalAddressEdit);
  tcpForm->addRow("Local Port:", _tcpLocalPortSpin);

  _tcpAddressEdit = new QLineEdit(tcpPage);
  _tcpAddressEdit->setPlaceholderText("127.0.0.1");
  _tcpAddressEdit->setText("127.0.0.1");
  _tcpPortSpin = new QSpinBox(tcpPage);
  _tcpPortSpin->setRange(1, 65535);
  _tcpPortSpin->setValue(5760);  // ArduPilot SITL's default TCP port
  tcpForm->addRow("Target Address:", _tcpAddressEdit);
  tcpForm->addRow("Target Port:", _tcpPortSpin);
  tcpForm->addRow(new QLabel("Connects to a MAVLink TCP server (an autopilot,\n"
                              "SITL, or mavlink-router). Reconnects on its own if\n"
                              "the connection drops.",
                              tcpPage));

  _stack->addWidget(tcpPage);

  mainLayout->addWidget(_stack);

  connect(_typeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), _stack, &QStackedWidget::setCurrentIndex);

  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel, this);
  auto* continueButton = buttons->addButton("Open without connection", QDialogButtonBox::ActionRole);
  auto* connectButton = buttons->addButton("Connect", QDialogButtonBox::AcceptRole);
  connectButton->setDefault(true);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  connect(continueButton, &QPushButton::clicked, this, &QDialog::accept);
  connect(connectButton, &QPushButton::clicked, this, &ConnectDialog::onConnectClicked);
  mainLayout->addWidget(buttons);

  refreshSerialPorts();
  // After the port list, so a remembered port that is plugged in is picked
  // from it, and one that is not is still shown as typed.
  loadSettings();

  // The dialog is laid out at desktop metrics like every other window, so on
  // a phone it needs the same treatment: scaled onto the screen rather than
  // opened wider than it. 480x460 is roughly what the form asks for.
  ScreenScaling::applyPreferredSize(this, 480, 460);
}

void ConnectDialog::loadSettings()
{
  QSettings settings("autopilot_tools", "autopilot_tools");
  settings.beginGroup("Connection");
  // Each field keeps its default when nothing was stored for it.
  const int type = settings.value("type", _typeCombo->currentIndex()).toInt();
  if (type >= 0 && type < _typeCombo->count())
  {
    _typeCombo->setCurrentIndex(type);
  }

  _portCombo->setCurrentText(settings.value("serialPort", _portCombo->currentText()).toString());
  _baudCombo->setCurrentText(settings.value("serialBaud", _baudCombo->currentText()).toString());

  _udpLocalAddressEdit->setText(settings.value("udpLocalAddress", _udpLocalAddressEdit->text()).toString());
  _udpLocalPortSpin->setValue(settings.value("udpLocalPort", _udpLocalPortSpin->value()).toInt());
  _udpAddressEdit->setText(settings.value("udpTargetAddress", _udpAddressEdit->text()).toString());
  _udpPortSpin->setValue(settings.value("udpTargetPort", _udpPortSpin->value()).toInt());

  _tcpLocalAddressEdit->setText(settings.value("tcpLocalAddress", _tcpLocalAddressEdit->text()).toString());
  _tcpLocalPortSpin->setValue(settings.value("tcpLocalPort", _tcpLocalPortSpin->value()).toInt());
  _tcpAddressEdit->setText(settings.value("tcpTargetAddress", _tcpAddressEdit->text()).toString());
  _tcpPortSpin->setValue(settings.value("tcpTargetPort", _tcpPortSpin->value()).toInt());
  settings.endGroup();
}

void ConnectDialog::saveSettings() const
{
  // Every page, not just the one used: switching type later should still
  // find the other pages as they were last left.
  QSettings settings("autopilot_tools", "autopilot_tools");
  settings.beginGroup("Connection");
  settings.setValue("type", _typeCombo->currentIndex());

  settings.setValue("serialPort", _portCombo->currentText().trimmed());
  settings.setValue("serialBaud", _baudCombo->currentText().trimmed());

  settings.setValue("udpLocalAddress", _udpLocalAddressEdit->text().trimmed());
  settings.setValue("udpLocalPort", _udpLocalPortSpin->value());
  settings.setValue("udpTargetAddress", _udpAddressEdit->text().trimmed());
  settings.setValue("udpTargetPort", _udpPortSpin->value());

  settings.setValue("tcpLocalAddress", _tcpLocalAddressEdit->text().trimmed());
  settings.setValue("tcpLocalPort", _tcpLocalPortSpin->value());
  settings.setValue("tcpTargetAddress", _tcpAddressEdit->text().trimmed());
  settings.setValue("tcpTargetPort", _tcpPortSpin->value());
  settings.endGroup();
}

void ConnectDialog::refreshSerialPorts()
{
  const QString current = _portCombo->currentText();
  _portCombo->clear();
  for (const auto& info : QSerialPortInfo::availablePorts())
  {
    _portCombo->addItem(info.portName());
  }
  if (!current.isEmpty())
  {
    _portCombo->setCurrentText(current);
  }
}

void ConnectDialog::onConnectClicked()
{
  std::unique_ptr<MavlinkLink> link;

  if (_typeCombo->currentIndex() == 0)
  {
    const QString port = _portCombo->currentText().trimmed();
    if (port.isEmpty())
    {
      QMessageBox::warning(this, "Missing port", "Please select or enter a serial port.");
      return;
    }
    bool baudOk = false;
    const int baud = _baudCombo->currentText().trimmed().toInt(&baudOk);
    if (!baudOk || baud < 300 || baud > 3000000)
    {
      QMessageBox::warning(this, "Invalid baud rate", "Please select or enter a baud rate between 300 and 3000000.");
      return;
    }
    link = std::make_unique<SerialLink>(port, baud);
  }
  else if (_typeCombo->currentIndex() == 1)
  {
    QHostAddress address;
    if (!address.setAddress(_udpAddressEdit->text().trimmed()))
    {
      QMessageBox::warning(this, "Invalid address", "Please enter a valid target IP address.");
      return;
    }

    // An empty local address means "any interface", same as 0.0.0.0.
    const QString localText = _udpLocalAddressEdit->text().trimmed();
    QHostAddress localAddress = QHostAddress::AnyIPv4;
    if (!localText.isEmpty() && !localAddress.setAddress(localText))
    {
      QMessageBox::warning(this, "Invalid address", "Please enter a valid local IP address.");
      return;
    }

    link = std::make_unique<UdpLink>(address, static_cast<quint16>(_udpPortSpin->value()), localAddress,
                                     static_cast<quint16>(_udpLocalPortSpin->value()));
  }
  else
  {
    // TCP: a host name is resolved so "localhost" and the like work, not
    // just literal IP addresses.
    const QString hostText = _tcpAddressEdit->text().trimmed();
    QHostAddress address;
    if (!address.setAddress(hostText))
    {
      const QHostInfo info = QHostInfo::fromName(hostText);
      if (info.error() != QHostInfo::NoError || info.addresses().isEmpty())
      {
        QMessageBox::warning(this, "Invalid address", "Please enter a valid target host or IP address.");
        return;
      }
      address = info.addresses().first();
    }

    auto tcpLink = std::make_unique<TcpLink>(address, static_cast<quint16>(_tcpPortSpin->value()));

    const QString tcpLocalText = _tcpLocalAddressEdit->text().trimmed();
    QHostAddress tcpLocalAddress;
    if (!tcpLocalText.isEmpty() && tcpLocalText != "0.0.0.0")
    {
      if (!tcpLocalAddress.setAddress(tcpLocalText))
      {
        QMessageBox::warning(this, "Invalid address", "Please enter a valid local IP address.");
        return;
      }
      tcpLink->setLocalAddress(tcpLocalAddress);
    }
    const quint16 tcpLocalPort = static_cast<quint16>(_tcpLocalPortSpin->value());
    if (tcpLocalPort != 0)
    {
      tcpLink->setLocalPort(tcpLocalPort);
    }
    link = std::move(tcpLink);
  }

  MavlinkLink* linkPtr = link.get();
  QString errorMessage;
  // linkPtr outlives this function - it's handed off via takeLink() to
  // MainWindow, which keeps using the same underlying object (e.g. for
  // SerialLink's auto-reconnect). A connection capturing errorMessage by
  // reference must not survive past this function returning, or a later
  // errorOccurred (from a reconnect attempt, long after this stack frame
  // and its errorMessage are gone) would write through a dangling
  // reference - so disconnect explicitly rather than relying on `this`
  // (the dialog, which main() keeps alive for the whole program) to ever
  // tear the connection down.
  QMetaObject::Connection connection =
      connect(linkPtr, &MavlinkLink::errorOccurred, this, [&errorMessage](const QString& msg) { errorMessage = msg; });

  const bool opened = link->open();
  disconnect(connection);

  if (!opened)
  {
    QMessageBox::critical(this, "Connection failed",
                           errorMessage.isEmpty() ? "Failed to open the connection." : errorMessage);
    return;
  }

  // Only a connection that actually opened is worth coming back to.
  saveSettings();
  _link = std::move(link);
  accept();
}

std::unique_ptr<MavlinkLink> ConnectDialog::takeLink()
{
  return std::move(_link);
}
