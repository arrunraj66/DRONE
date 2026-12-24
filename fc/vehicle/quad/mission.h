// mission.h: a list of places to fly to, one after the other (piece 41).
// Flight-side data only. Places are latitude and longitude, like MAVLink and every ground station; the flight code turns
// them into metres on its own map when the mission starts.
#pragma once

constexpr int MISSION_MAX = 200;         // longest mission accepted

struct Waypoint {
    double lat_deg = 0, lon_deg = 0;     // where. For a landing point, 0 and 0 mean "land right here"
    float  height_m = 5;                 // how high above the start, while flying to it
    float  hold_s = 0;                   // wait this long on arrival before going on
    bool   land = false;                 // true: come down here and switch the motors off (the last item)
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
