// mav_inspect.h: turn the bytes of ANY MAVLink message into "field = value" text, using the field table that ships with the MAVLink headers (piece M6).
// Pure functions: no window, no wire. The message may have been shortened by MAVLink 2 (trailing zeros are left off), so missing bytes read as zero.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <utility>
#include <vector>
// the field table is only compiled into the MAVLink headers when asked for; include this header BEFORE any other MAVLink header in the same file
#ifndef MAVLINK_USE_MESSAGE_INFO
#define MAVLINK_USE_MESSAGE_INFO
#endif
#include "mavlink.h"

namespace mavinspect {

inline const char* name_of(uint32_t msgid) {
    const mavlink_message_info_t* i = mavlink_get_message_info_by_id(msgid);
    return i ? i->name : "(unknown message)";
}

inline std::string one_value(const uint8_t* p, mavlink_message_type_t type) {
    char b[48];
    switch (type) {
        case MAVLINK_TYPE_CHAR:     std::snprintf(b, sizeof b, "%c", p[0] >= 32 && p[0] < 127 ? (char)p[0] : '?');  break;
        case MAVLINK_TYPE_UINT8_T:  std::snprintf(b, sizeof b, "%u", (unsigned)p[0]);  break;
        case MAVLINK_TYPE_INT8_T:   std::snprintf(b, sizeof b, "%d", (int)(int8_t)p[0]);  break;
        case MAVLINK_TYPE_UINT16_T: { uint16_t v;  std::memcpy(&v, p, 2);  std::snprintf(b, sizeof b, "%u", (unsigned)v);  break; }
        case MAVLINK_TYPE_INT16_T:  { int16_t v;   std::memcpy(&v, p, 2);  std::snprintf(b, sizeof b, "%d", (int)v);  break; }
        case MAVLINK_TYPE_UINT32_T: { uint32_t v;  std::memcpy(&v, p, 4);  std::snprintf(b, sizeof b, "%lu", (unsigned long)v);  break; }
        case MAVLINK_TYPE_INT32_T:  { int32_t v;   std::memcpy(&v, p, 4);  std::snprintf(b, sizeof b, "%ld", (long)v);  break; }
        case MAVLINK_TYPE_UINT64_T: { uint64_t v;  std::memcpy(&v, p, 8);  std::snprintf(b, sizeof b, "%llu", (unsigned long long)v);  break; }
        case MAVLINK_TYPE_INT64_T:  { int64_t v;   std::memcpy(&v, p, 8);  std::snprintf(b, sizeof b, "%lld", (long long)v);  break; }
        case MAVLINK_TYPE_FLOAT:    { float v;     std::memcpy(&v, p, 4);  std::snprintf(b, sizeof b, "%.6g", (double)v);  break; }
        case MAVLINK_TYPE_DOUBLE:   { double v;    std::memcpy(&v, p, 8);  std::snprintf(b, sizeof b, "%.10g", v);  break; }
        default: std::snprintf(b, sizeof b, "?");
    }
    return b;
}
inline size_t type_size(mavlink_message_type_t t) {
    switch (t) {
        case MAVLINK_TYPE_CHAR: case MAVLINK_TYPE_UINT8_T: case MAVLINK_TYPE_INT8_T: return 1;
        case MAVLINK_TYPE_UINT16_T: case MAVLINK_TYPE_INT16_T: return 2;
        case MAVLINK_TYPE_UINT32_T: case MAVLINK_TYPE_INT32_T: case MAVLINK_TYPE_FLOAT: return 4;
        default: return 8;
    }
}

// Every field of the message as (name, text). Arrays show their first 8 numbers; a char array shows as text.
inline std::vector<std::pair<std::string, std::string>> fields(uint32_t msgid, const uint8_t* payload, size_t len) {
    std::vector<std::pair<std::string, std::string>> out;
    const mavlink_message_info_t* info = mavlink_get_message_info_by_id(msgid);
    if (!info) return out;
    uint8_t buf[256] = {0};  std::memcpy(buf, payload, len < sizeof buf ? len : sizeof buf);
    for (unsigned f = 0; f < info->num_fields; ++f) {
        const mavlink_field_info_t& fi = info->fields[f];
        const size_t sz = type_size(fi.type);
        if (fi.array_length == 0) { out.push_back({fi.name, one_value(buf + fi.wire_offset, fi.type)});  continue; }
        std::string s;
        if (fi.type == MAVLINK_TYPE_CHAR) {
            for (unsigned i = 0; i < fi.array_length && buf[fi.wire_offset + i]; ++i) s += (char)buf[fi.wire_offset + i];
        } else {
            for (unsigned i = 0; i < fi.array_length && i < 8; ++i) { if (i) s += ", ";  s += one_value(buf + fi.wire_offset + i * sz, fi.type); }
            if (fi.array_length > 8) s += ", ...";
        }
        out.push_back({fi.name, s});
    }
    return out;
}

inline std::string hex(const uint8_t* p, size_t n, size_t max = 32) {
    std::string s;  char b[4];
    for (size_t i = 0; i < n && i < max; ++i) { std::snprintf(b, sizeof b, "%02X", p[i]);  if (i) s += ' ';  s += b; }
    if (n > max) s += " ...";
    return s;
}

}  // namespace mavinspect
