#include "connect_dialog.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSerialPortInfo>
#include <QIntValidator>
#include <QSpinBox>
#include <QStackedWidget>
#include <QVBoxLayout>
#include <QWidget>

#include "serial_link.h"
#include "screen_scaling.h"
#include "udp_link.h"
#include <QLineEdit>

ConnectDialog::ConnectDialog(QWidget* parent) : QDialog(parent)
{
  setWindowTitle("Connect to MAVLink");

  auto* mainLayout = new QVBoxLayout(this);

  _typeCombo = new QComboBox(this);
  _typeCombo->addItem("Serial");
  _typeCombo->addItem("UDP");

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

  // The dialog is laid out at desktop metrics like every other window, so on
  // a phone it needs the same treatment: scaled onto the screen rather than
  // opened wider than it. 480x460 is roughly what the form asks for.
  ScreenScaling::applyPreferredSize(this, 480, 460);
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
  else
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

  _link = std::move(link);
  accept();
}

std::unique_ptr<MavlinkLink> ConnectDialog::takeLink()
{
  return std::move(_link);
}
