// hitl_proto.h: what travels between the PC and the board in HITL. Used by both sides. No heap.
// On the wire: COBS( type, seq, payload, crc32 ) then one 0x00 byte.
#pragma once
#include <stdint.h>
#include <string.h>

namespace hitl {
// MAV_UP / MAV_DOWN carry the ground station's MAVLink bytes, when the BOARD is the autopilot (batch 3).
enum : uint8_t { CFG = 1, SENSORS = 2, ACT = 3, MAV_UP = 4, MAV_DOWN = 5 };
enum : uint8_t { NEW_BARO = 1, NEW_MAG = 2, NEW_GPS = 4 };
#pragma pack(push, 1)
// autopilot: 0 = the PC says arm / take off / land (viewer). 1 = the board takes its orders over MAVLink (sitl --hitl).
struct CfgMsg    { double hover, climb, mix[12], mag_q[4], mag_off[3]; uint8_t autopilot; };
struct SensorMsg { uint64_t t_us; uint8_t flags, armed, waiting, mode; float target_m, throttle, roll, pitch, yaw;
                   float gyro[3], accel[3], baro_pa, mag[3]; double lat, lon; float alt, vel[3]; uint8_t fix, sats; float volts, amps, batt_pct; };
struct ActMsg    { uint64_t t_us; float motor[4]; uint8_t armed, waiting, mode; float roll, pitch, yaw, height; uint32_t cycles, bad; };
#pragma pack(pop)
constexpr size_t MAX_PAYLOAD = 200, MAX_WIRE = MAX_PAYLOAD + 12;

inline uint32_t crc32(const uint8_t* d, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    while (n--) { c ^= *d++;  for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
    return ~c;
}
// Build one frame into out (MAX_WIRE bytes). Returns its length.
inline size_t encode(uint8_t type, uint16_t seq, const void* payload, size_t n, uint8_t* out) {
    uint8_t raw[MAX_PAYLOAD + 7];
    raw[0] = type;  memcpy(raw + 1, &seq, 2);  memcpy(raw + 3, payload, n);
    const uint32_t c = crc32(raw, n + 3);  memcpy(raw + n + 3, &c, 4);
    size_t code_at = 0, w = 1;  uint8_t code = 1;
    for (size_t i = 0; i < n + 7; ++i) {
        if (raw[i] == 0) { out[code_at] = code;  code_at = w++;  code = 1; }
        else { out[w++] = raw[i];  if (++code == 0xFF) { out[code_at] = code;  code_at = w++;  code = 1; } }
    }
    out[code_at] = code;  out[w++] = 0;
    return w;
}
class Decoder {
public:
    uint8_t type = 0;  uint16_t seq = 0;  uint32_t bad = 0;  size_t len = 0;
    const uint8_t* payload() const { return raw_ + 3; }
    // Feed one byte. True when a good frame is complete.
    bool feed(uint8_t b) {
        if (b != 0) { if (n_ < MAX_WIRE) buf_[n_++] = b;  else over_ = true;  return false; }
        const size_t n = n_;  const bool over = over_;  n_ = 0;  over_ = false;
        if (n == 0) return false;
        size_t r = 0, w = 0;
        while (!over && r < n) {
            const uint8_t code = buf_[r++];
            for (uint8_t i = 1; i < code; ++i) { if (r >= n || w >= sizeof raw_) { ++bad;  return false; }  raw_[w++] = buf_[r++]; }
            if (code != 0xFF && r < n) { if (w >= sizeof raw_) { ++bad;  return false; }  raw_[w++] = 0; }
        }
        uint32_t c = 0;  if (w >= 7) memcpy(&c, raw_ + w - 4, 4);
        if (over || w < 7 || c != crc32(raw_, w - 4)) { ++bad;  return false; }
        type = raw_[0];  memcpy(&seq, raw_ + 1, 2);  len = w - 7;
        return true;
    }
private:
    uint8_t buf_[MAX_WIRE], raw_[MAX_PAYLOAD + 8];  size_t n_ = 0;  bool over_ = false;
};
}  // namespace hitl
