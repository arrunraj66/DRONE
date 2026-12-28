// mission.h: a list of places to fly to, one after the other (piece 41).
// Flight-side data only. Places are latitude and longitude, like MAVLink and every ground station; the flight code turns
// them into metres on its own map when the mission starts.
#pragma once
#include <cstdint>

constexpr int MISSION_MAX = 200;         // longest mission accepted

// Most items are places to fly to. The others do something on the spot and go straight on to the next item.
enum class DoCmd : uint8_t { None, Speed, Yaw, Release, Jump };

struct Waypoint {
    double lat_deg = 0, lon_deg = 0;     // where. For a landing point, 0 and 0 mean "land right here"
    float  height_m = 5;                 // how high above the start, while flying to it
    float  hold_s = 0;                   // wait this long on arrival before going on
    bool   land = false;                 // true: come down here and switch the motors off (the last item)
    DoCmd  cmd = DoCmd::None;            // not None: no place to fly to, just do this
    float  arg = 0;                      // Speed: m/s. Yaw: degrees from north. Jump: the item to go back to
    int    times = 0;                    // Jump: how many times to go back
};

// The list itself: a fixed array, no memory is ever asked for (piece 45).
struct MissionList {
    Waypoint items[MISSION_MAX];
    int n = 0;
    int  size() const  { return n; }
    bool empty() const { return n == 0; }
    void clear()       { n = 0; }
    const Waypoint& operator[](int i) const { return items[i]; }
    const Waypoint* begin() const { return items; }
    const Waypoint* end() const   { return items + n; }
};
