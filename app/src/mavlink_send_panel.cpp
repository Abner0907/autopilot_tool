#include "mavlink_send_panel.h"

#include "mavlink_fields.h"

#include <QComboBox>
#include <QDateTime>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTableWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace
{
enum
{
  kColumnField = 0,
  kColumnType,
  kColumnValue,
  kColumnCount
};

constexpr int kDefaultSystemId = 1;
constexpr int kDefaultComponentId = 1;

// COMMAND_LONG is what gets hand-sent far more often than anything else,
// so the form opens on it.
constexpr quint32 kDefaultMsgid = MAVLINK_MSG_ID_COMMAND_LONG;

// Each send logs two lines (summary + hex), so this keeps the last 500.
constexpr int kMaxLogLines = 1000;

const char* const kErrorColor = "#d63b3b";
const char* const kWarningColor = "#e6c200";
const char* const kOkColor = "#2eb82e";

struct MessageName
{
  const char* name;
  uint32_t msgid;
};

const char* typeName(mavlink_message_type_t type)
{
  switch (type)
  {
    case MAVLINK_TYPE_CHAR:
      return "char";
    case MAVLINK_TYPE_UINT8_T:
      return "uint8_t";
    case MAVLINK_TYPE_INT8_T:
      return "int8_t";
    case MAVLINK_TYPE_UINT16_T:
      return "uint16_t";
    case MAVLINK_TYPE_INT16_T:
      return "int16_t";
    case MAVLINK_TYPE_UINT32_T:
      return "uint32_t";
    case MAVLINK_TYPE_INT32_T:
      return "int32_t";
    case MAVLINK_TYPE_UINT64_T:
      return "uint64_t";
    case MAVLINK_TYPE_INT64_T:
      return "int64_t";
    case MAVLINK_TYPE_FLOAT:
      return "float";
    case MAVLINK_TYPE_DOUBLE:
      return "double";
  }
  return "?";
}

template <typename T>
void store(uint8_t* dest, T value)
{
  std::memcpy(dest, &value, sizeof(value));
}

template <typename T>
bool storeInRange(qint64 value, uint8_t* dest)
{
  if (value < static_cast<qint64>(std::numeric_limits<T>::min()) ||
      value > static_cast<qint64>(std::numeric_limits<T>::max()))
  {
    return false;
  }
  store(dest, static_cast<T>(value));
  return true;
}

// One numeric element - a scalar field, or one entry of an array field -
// parsed from `text` and written at `dest` in the payload. False if the
// text is not a number of that kind or does not fit the field's type:
// silently truncating 300 into a uint8_t would send 44, which is exactly
// the kind of surprise this form must not produce.
//
// Integers take decimal or 0x-prefixed hex. Deliberately not base 0
// (auto-detect), which would read a leading zero as octal - "010" meaning
// 8 is not what anyone typing into this form means.
bool encodeNumeric(const QString& text, mavlink_message_type_t type, uint8_t* dest)
{
  if (type == MAVLINK_TYPE_FLOAT || type == MAVLINK_TYPE_DOUBLE)
  {
    // NaN is meaningful on the wire (COMMAND_LONG/COMMAND_INT use it for
    // "leave this unchanged"), so it has to be enterable.
    const QString lower = text.toLower();
    double value = 0.0;
    if (lower == "nan")
    {
      value = std::numeric_limits<double>::quiet_NaN();
    }
    else if (lower == "inf" || lower == "+inf" || lower == "-inf")
    {
      value = lower.startsWith('-') ? -std::numeric_limits<double>::infinity()
                                    : std::numeric_limits<double>::infinity();
    }
    else
    {
      bool ok = false;
      value = text.toDouble(&ok);
      if (!ok)
      {
        return false;
      }
    }

    if (type == MAVLINK_TYPE_DOUBLE)
    {
      store(dest, value);
      return true;
    }
    if (std::isfinite(value) && std::fabs(value) > FLT_MAX)
    {
      return false;
    }
    store(dest, static_cast<float>(value));
    return true;
  }

  const bool isHex = text.startsWith("0x", Qt::CaseInsensitive);
  const QString digits = isHex ? text.mid(2) : text;
  const int base = isHex ? 16 : 10;
  bool ok = false;

  if (type == MAVLINK_TYPE_UINT64_T)
  {
    // toULongLong() is not reliably strict about a leading minus sign.
    if (digits.startsWith('-'))
    {
      return false;
    }
    const quint64 value = digits.toULongLong(&ok, base);
    if (ok)
    {
      store(dest, static_cast<uint64_t>(value));
    }
    return ok;
  }

  const qint64 value = digits.toLongLong(&ok, base);
  if (!ok)
  {
    return false;
  }

  switch (type)
  {
    case MAVLINK_TYPE_UINT8_T:
      return storeInRange<uint8_t>(value, dest);
    case MAVLINK_TYPE_INT8_T:
      return storeInRange<int8_t>(value, dest);
    case MAVLINK_TYPE_UINT16_T:
      return storeInRange<uint16_t>(value, dest);
    case MAVLINK_TYPE_INT16_T:
      return storeInRange<int16_t>(value, dest);
    case MAVLINK_TYPE_UINT32_T:
      return storeInRange<uint32_t>(value, dest);
    case MAVLINK_TYPE_INT32_T:
      return storeInRange<int32_t>(value, dest);
    case MAVLINK_TYPE_INT64_T:
      store(dest, static_cast<int64_t>(value));
      return true;
    default:
      return false;
  }
}
}  // namespace

MavlinkSendPanel::MavlinkSendPanel(MavlinkReceiver* receiver, QWidget* parent) : QWidget(parent), _receiver(receiver)
{
  auto* layout = new QVBoxLayout(this);

  auto* warning = new QLabel("Sends exactly the message built below - the only check is that each value fits its "
                             "field's type. With the default sysid/compid of 1/1 the packet claims to come from the "
                             "autopilot itself, not from this ground station.",
                             this);
  warning->setWordWrap(true);
  warning->setStyleSheet(QString("color: %1;").arg(kWarningColor));
  layout->addWidget(warning);

  // MAVLINK_MESSAGE_NAMES is sorted by name for mavlink_get_message_info_by_name()'s
  // bisection; the list reads better in id order, as the spec does.
  static const MessageName kNames[] = MAVLINK_MESSAGE_NAMES;
  std::vector<MessageName> names(std::begin(kNames), std::end(kNames));
  std::sort(names.begin(), names.end(),
            [](const MessageName& a, const MessageName& b) { return a.msgid < b.msgid; });
  for (const auto& entry : names)
  {
    // Only offer what can actually be packed: a message needs both its
    // field table and its CRC entry.
    if (mavlink_get_message_info_by_id(entry.msgid) && mavlink_get_msg_entry(entry.msgid))
    {
      _messages.push_back({ QString::fromLatin1(entry.name), entry.msgid });
    }
  }

  // --- Search ---
  auto* searchRow = new QHBoxLayout;
  searchRow->addWidget(new QLabel("Search:", this));
  _searchEdit = new QLineEdit(this);
  _searchEdit->setPlaceholderText("Message ID or name, e.g. 77 or command ack");
  _searchEdit->setClearButtonEnabled(true);
  connect(_searchEdit, &QLineEdit::textChanged, this, &MavlinkSendPanel::onSearchTextChanged);
  // Enter with several candidates left opens the list to pick from; with
  // just one, the message is already chosen and the fields are next.
  connect(_searchEdit, &QLineEdit::returnPressed, this, [this]() {
    if (_messageCombo->count() > 1)
    {
      _messageCombo->showPopup();
    }
    else
    {
      _fieldTable->setFocus();
    }
  });
  searchRow->addWidget(_searchEdit, /*stretch=*/1);
  _matchLabel = new QLabel(this);
  searchRow->addWidget(_matchLabel);
  layout->addLayout(searchRow);

  // --- Message and header ids ---
  auto* headerRow = new QHBoxLayout;

  headerRow->addWidget(new QLabel("Message:", this));
  _messageCombo = new QComboBox(this);
  _messageCombo->setMaxVisibleItems(20);
  headerRow->addWidget(_messageCombo, /*stretch=*/1);

  headerRow->addWidget(new QLabel("System ID:", this));
  _sysidSpin = new QSpinBox(this);
  _sysidSpin->setRange(0, 255);
  _sysidSpin->setValue(kDefaultSystemId);
  _sysidSpin->setToolTip("Header sysid: which system the packet claims to come from.");
  headerRow->addWidget(_sysidSpin);

  headerRow->addWidget(new QLabel("Component ID:", this));
  _compidSpin = new QSpinBox(this);
  _compidSpin->setRange(0, 255);
  _compidSpin->setValue(kDefaultComponentId);
  _compidSpin->setToolTip("Header compid: which component the packet claims to come from.");
  headerRow->addWidget(_compidSpin);

  layout->addLayout(headerRow);

  auto* hint = new QLabel("Arrays take values separated by commas or spaces. Integers also accept 0x hex, floats "
                          "accept nan and inf. Anything left empty is sent as 0.",
                          this);
  hint->setWordWrap(true);
  layout->addWidget(hint);

  // --- Fields ---
  _fieldTable = new QTableWidget(0, kColumnCount, this);
  _fieldTable->setHorizontalHeaderLabels({ "Field", "Type", "Value" });
  _fieldTable->horizontalHeader()->setSectionResizeMode(kColumnField, QHeaderView::ResizeToContents);
  _fieldTable->horizontalHeader()->setSectionResizeMode(kColumnType, QHeaderView::ResizeToContents);
  _fieldTable->horizontalHeader()->setSectionResizeMode(kColumnValue, QHeaderView::Stretch);
  _fieldTable->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::SelectedClicked |
                               QAbstractItemView::EditKeyPressed | QAbstractItemView::AnyKeyPressed);
  _fieldTable->verticalHeader()->setVisible(false);
  layout->addWidget(_fieldTable, /*stretch=*/2);

  // --- Send ---
  auto* buttonRow = new QHBoxLayout;
  _sendButton = new QPushButton("Send", this);
  connect(_sendButton, &QPushButton::clicked, this, &MavlinkSendPanel::onSendClicked);
  buttonRow->addWidget(_sendButton);
  buttonRow->addStretch();
  layout->addLayout(buttonRow);

  _statusLabel = new QLabel(this);
  _statusLabel->setWordWrap(true);
  layout->addWidget(_statusLabel);

  _log = new QPlainTextEdit(this);
  _log->setReadOnly(true);
  _log->setMaximumBlockCount(kMaxLogLines);
  _log->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
  _log->setPlaceholderText("Sent packets appear here, with their bytes as they went on the wire.");
  layout->addWidget(_log, /*stretch=*/1);

  // Fill the list (no search yet: every message), then open on the default.
  onSearchTextChanged(QString());
  const int defaultIndex = _messageCombo->findData(static_cast<uint>(kDefaultMsgid));
  _messageCombo->setCurrentIndex(defaultIndex >= 0 ? defaultIndex : 0);

  connect(_messageCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          &MavlinkSendPanel::onMessageChanged);
  onMessageChanged();
}

bool MavlinkSendPanel::hasSelection() const
{
  return _messageCombo->currentIndex() >= 0;
}

quint32 MavlinkSendPanel::selectedMsgid() const
{
  return _messageCombo->currentData().toUInt();
}

void MavlinkSendPanel::onSearchTextChanged(const QString& text)
{
  // Names are matched with spaces read as underscores, so "command ack"
  // finds COMMAND_ACK without typing the underscore.
  const QString query = text.trimmed().replace(' ', '_');
  bool isId = false;
  const uint queryId = query.toUInt(&isId);

  // Best matches first: an exact id or name, then an id or name that
  // starts with the query, then a name that merely contains it. Within a
  // rank the list stays in id order (stable sort).
  enum Rank
  {
    kExact = 0,
    kPrefix,
    kContains
  };
  std::vector<std::pair<int, const MessageEntry*>> matches;
  for (const auto& message : _messages)
  {
    int rank = -1;
    if (query.isEmpty())
    {
      rank = kExact;
    }
    else if (isId && message.msgid == queryId)
    {
      rank = kExact;
    }
    else if (isId && QString::number(message.msgid).startsWith(query))
    {
      rank = kPrefix;
    }
    else if (message.name.compare(query, Qt::CaseInsensitive) == 0)
    {
      rank = kExact;
    }
    else if (message.name.startsWith(query, Qt::CaseInsensitive))
    {
      rank = kPrefix;
    }
    else if (message.name.contains(query, Qt::CaseInsensitive))
    {
      rank = kContains;
    }

    if (rank >= 0)
    {
      matches.emplace_back(rank, &message);
    }
  }
  std::stable_sort(matches.begin(), matches.end(),
                   [](const auto& a, const auto& b) { return a.first < b.first; });

  const bool hadSelection = hasSelection();
  const quint32 previousMsgid = hadSelection ? selectedMsgid() : 0;

  {
    // Repopulating would otherwise fire currentIndexChanged once per
    // clear/insert, rebuilding the field form for messages only passed
    // through on the way.
    const QSignalBlocker blocker(_messageCombo);
    _messageCombo->clear();
    for (const auto& match : matches)
    {
      _messageCombo->addItem(QString("%1 (%2)").arg(match.second->name).arg(match.second->msgid),
                             static_cast<uint>(match.second->msgid));
    }

    // Typing a search means looking for something else, so jump to the
    // best match. Clearing it does not: keep whatever was being edited.
    int index = 0;
    if (query.isEmpty() && hadSelection)
    {
      index = qMax(0, _messageCombo->findData(static_cast<uint>(previousMsgid)));
    }
    _messageCombo->setCurrentIndex(matches.empty() ? -1 : index);
  }

  if (query.isEmpty())
  {
    _matchLabel->setText(QString("%1 messages").arg(matches.size()));
  }
  else
  {
    _matchLabel->setText(matches.empty() ? QString("no match") : QString("%1 of %2").arg(matches.size()).arg(_messages.size()));
  }

  // Only rebuild the form when the message actually changed: re-finding
  // the same one must not wipe the values already typed into it.
  if (hasSelection() != hadSelection || (hasSelection() && selectedMsgid() != previousMsgid))
  {
    onMessageChanged();
  }
}

void MavlinkSendPanel::onMessageChanged()
{
  _fieldTable->setRowCount(0);
  if (!hasSelection())
  {
    _sendButton->setEnabled(false);
    setStatus("No message matches the search.", kWarningColor);
    return;
  }

  const quint32 msgid = selectedMsgid();
  const mavlink_message_info_t* info = mavlink_get_message_info_by_id(msgid);
  const mavlink_msg_entry_t* entry = mavlink_get_msg_entry(msgid);
  _sendButton->setEnabled(info && entry);
  if (!info || !entry)
  {
    return;
  }

  // target_system/target_component start out addressed at the vehicle that
  // is actually connected, which is nearly always what is wanted.
  const int targetSystem = _receiver->hasVehicle() ? _receiver->targetSystem() : kDefaultSystemId;
  const int targetComponent = _receiver->hasVehicle() ? _receiver->targetComponent() : kDefaultComponentId;

  // One row per field, in the XML's order (info->fields), which is how the
  // spec documents them - not the size-sorted wire order.
  _fieldTable->setRowCount(static_cast<int>(info->num_fields));
  for (unsigned int i = 0; i < info->num_fields; ++i)
  {
    const mavlink_field_info_t& field = info->fields[i];
    const int row = static_cast<int>(i);
    const QString name = QString::fromLatin1(field.name);

    QString type = typeName(field.type);
    if (field.array_length > 0)
    {
      type += QString("[%1]").arg(field.array_length);
    }
    // MAVLink 2 extension fields sit past the message's minimum length.
    if (field.wire_offset >= entry->min_msg_len)
    {
      type += " (ext)";
    }

    QString value;
    QString tooltip;
    if (field.type == MAVLINK_TYPE_CHAR)
    {
      tooltip = QString("Text, at most %1 bytes; the rest is zero-filled.").arg(qMax(1u, field.array_length));
    }
    else if (field.array_length > 0)
    {
      tooltip = QString("Up to %1 values; missing ones are sent as 0.").arg(field.array_length);
    }
    else if (name == "target_system")
    {
      value = QString::number(targetSystem);
    }
    else if (name == "target_component")
    {
      value = QString::number(targetComponent);
    }
    else
    {
      value = "0";
    }

    auto* nameItem = new QTableWidgetItem(name);
    nameItem->setFlags(nameItem->flags() & ~Qt::ItemIsEditable);
    auto* typeItem = new QTableWidgetItem(type);
    typeItem->setFlags(typeItem->flags() & ~Qt::ItemIsEditable);
    auto* valueItem = new QTableWidgetItem(value);
    valueItem->setToolTip(tooltip);

    _fieldTable->setItem(row, kColumnField, nameItem);
    _fieldTable->setItem(row, kColumnType, typeItem);
    _fieldTable->setItem(row, kColumnValue, valueItem);
  }

  setStatus(QString());
}

bool MavlinkSendPanel::buildMessage(mavlink_message_t& msg, QString& error) const
{
  if (!hasSelection())
  {
    error = "No message selected.";
    return false;
  }

  const quint32 msgid = selectedMsgid();
  const mavlink_message_info_t* info = mavlink_get_message_info_by_id(msgid);
  const mavlink_msg_entry_t* entry = mavlink_get_msg_entry(msgid);
  if (!info || !entry)
  {
    error = QString("Message id %1 is not in the common dialect.").arg(msgid);
    return false;
  }

  // Zeroed first: every byte the form does not set must go out as 0, and
  // MAVLink 2's trailing-zero trimming in finalize relies on it too.
  std::memset(&msg, 0, sizeof(msg));
  uint8_t* payload = reinterpret_cast<uint8_t*>(_MAV_PAYLOAD_NON_CONST(&msg));

  static const QRegularExpression kSeparators("[,\\s]+");

  for (unsigned int i = 0; i < info->num_fields; ++i)
  {
    const mavlink_field_info_t& field = info->fields[i];
    const QTableWidgetItem* item = _fieldTable->item(static_cast<int>(i), kColumnValue);
    const QString text = item ? item->text() : QString();
    const QString name = QString::fromLatin1(field.name);
    const unsigned int capacity = qMax(1u, field.array_length);
    uint8_t* dest = payload + field.wire_offset;

    if (field.type == MAVLINK_TYPE_CHAR)
    {
      const QByteArray bytes = text.toUtf8();
      if (static_cast<unsigned int>(bytes.size()) > capacity)
      {
        error = QString("%1: %2 bytes of text, but the field holds %3.").arg(name).arg(bytes.size()).arg(capacity);
        return false;
      }
      std::memcpy(dest, bytes.constData(), static_cast<size_t>(bytes.size()));
      continue;
    }

    const QStringList elements = text.split(kSeparators, Qt::SkipEmptyParts);
    if (static_cast<unsigned int>(elements.size()) > capacity)
    {
      error = QString("%1: %2 values entered, but the field holds %3.").arg(name).arg(elements.size()).arg(capacity);
      return false;
    }

    const int elementSize = mavlinkTypeSize(field.type);
    for (int k = 0; k < elements.size(); ++k)
    {
      if (!encodeNumeric(elements[k], field.type, dest + k * elementSize))
      {
        const QString where = field.array_length > 0 ? QString("%1[%2]").arg(name).arg(k) : name;
        error = QString("%1: '%2' is not a valid %3.")
                    .arg(where, elements[k], QString::fromLatin1(typeName(field.type)));
        return false;
      }
    }
  }

  msg.msgid = msgid;
  mavlink_finalize_message(&msg, static_cast<uint8_t>(_sysidSpin->value()), static_cast<uint8_t>(_compidSpin->value()),
                           entry->min_msg_len, entry->max_msg_len, entry->crc_extra);
  return true;
}

void MavlinkSendPanel::onSendClicked()
{
  mavlink_message_t msg;
  QString error;
  if (!buildMessage(msg, error))
  {
    setStatus(error, kErrorColor);
    return;
  }

  // Serialized here only for the log; sendMavlinkMessage() produces the
  // same bytes from the same finalized message.
  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &msg);
  _receiver->sendMavlinkMessage(msg);

  const QString label = _messageCombo->itemText(_messageCombo->currentIndex());
  _log->appendPlainText(QString("%1  %2  sysid %3  compid %4  seq %5  %6 bytes")
                            .arg(QDateTime::currentDateTime().toString("HH:mm:ss.zzz"), label)
                            .arg(msg.sysid)
                            .arg(msg.compid)
                            .arg(msg.seq)
                            .arg(length));
  _log->appendPlainText(
      "    " +
      QString::fromLatin1(QByteArray(reinterpret_cast<const char*>(buffer), length).toHex(' ').toUpper()));

  if (_receiver->hasVehicle())
  {
    setStatus(QString("Sent %1.").arg(label), kOkColor);
  }
  else
  {
    setStatus(QString("Sent %1, but no vehicle heartbeat has been seen yet - nothing may be listening.").arg(label),
              kWarningColor);
  }
}

void MavlinkSendPanel::setStatus(const QString& message, const QString& color)
{
  _statusLabel->setStyleSheet(color.isEmpty() ? QString() : QString("color: %1;").arg(color));
  _statusLabel->setText(message);
}
