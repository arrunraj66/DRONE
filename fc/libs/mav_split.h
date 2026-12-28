// mav_split.h: cut a stream of bytes back into whole MAVLink messages, so each one travels in one piece (a UDP packet).
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

// length of the message that starts at d (n bytes available): 0 = need more bytes to tell, -1 = no message starts here
inline int mav_frame_length(const uint8_t* d, size_t n) {
    if (!n) return 0;
    if (d[0] == 0xFD) { if (n < 3) return 0;  return 12 + d[1] + ((d[2] & 1) ? 13 : 0); }     // version 2 (13 more if signed)
    if (d[0] == 0xFE) { if (n < 2) return 0;  return 8 + d[1]; }                             // version 1
    return -1;
}
// take every complete message off the front of `stream` and hand it to send(data, length)
template <class Send> void mav_split(std::vector<uint8_t>& stream, Send send) {
    size_t at = 0;
    while (at < stream.size()) {
        const int len = mav_frame_length(stream.data() + at, stream.size() - at);
        if (len < 0) { ++at;  continue; }                          // rubbish between messages: skip a byte
        if (len == 0 || at + (size_t)len > stream.size()) break;   // the rest has not arrived yet
        send(stream.data() + at, (size_t)len);  at += (size_t)len;
    }
    stream.erase(stream.begin(), stream.begin() + (long)at);
}
