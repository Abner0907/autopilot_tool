#pragma once

#include <cstdint>
#include <cstring>

#include <mavlink.h>

// Reading the individual fields out of a mavlink_message_t's payload,
// shared by the live inspector (mavlink_inspector.cpp) and the telemetry
// log parser (tlog_parser.cpp) - both take an arbitrary message and walk
// its MAVLINK_USE_MESSAGE_INFO field table, so the payload arithmetic
// belongs in one place.

// MAVLink 2 trims trailing zero bytes off the wire, so a field can be
// absent from a message that nominally has it. Its bytes then fall outside
// msg.len, where payload64 holds whatever the checksum aliasing left
// behind - reading it would report noise as a value.
//
// (This matches QGCMAVLinkMessage::_updateFields in QGC, which reads
// payload64 the same way - but does NOT appear to guard against this
// trimmed-checksum-aliasing case.)
inline bool mavlinkFieldWasTransmitted(unsigned int offset, unsigned int size, uint8_t msgLen)
{
  return offset + size <= msgLen;
}

inline int mavlinkTypeSize(uint8_t mavlinkType)
{
  switch (mavlinkType)
  {
    case MAVLINK_TYPE_CHAR:
    case MAVLINK_TYPE_UINT8_T:
    case MAVLINK_TYPE_INT8_T:
      return 1;
    case MAVLINK_TYPE_UINT16_T:
    case MAVLINK_TYPE_INT16_T:
      return 2;
    case MAVLINK_TYPE_UINT32_T:
    case MAVLINK_TYPE_INT32_T:
    case MAVLINK_TYPE_FLOAT:
      return 4;
    case MAVLINK_TYPE_UINT64_T:
    case MAVLINK_TYPE_INT64_T:
    case MAVLINK_TYPE_DOUBLE:
      return 8;
    default:
      return 1;
  }
}

// One numeric field at `offset` in the payload. The caller must have
// checked mavlinkFieldWasTransmitted() first.
inline double mavlinkReadNumeric(const uint8_t* payload, unsigned int offset, uint8_t mavlinkType)
{
  switch (mavlinkType)
  {
    case MAVLINK_TYPE_UINT8_T:
      return *(payload + offset);
    case MAVLINK_TYPE_INT8_T:
      return *reinterpret_cast<const int8_t*>(payload + offset);
    case MAVLINK_TYPE_UINT16_T:
    {
      uint16_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_INT16_T:
    {
      int16_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_UINT32_T:
    {
      uint32_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_INT32_T:
    {
      int32_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_UINT64_T:
    {
      uint64_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return static_cast<double>(v);
    }
    case MAVLINK_TYPE_INT64_T:
    {
      int64_t v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return static_cast<double>(v);
    }
    case MAVLINK_TYPE_FLOAT:
    {
      float v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    case MAVLINK_TYPE_DOUBLE:
    {
      double v;
      std::memcpy(&v, payload + offset, sizeof(v));
      return v;
    }
    default:
      return 0.0;
  }
}
