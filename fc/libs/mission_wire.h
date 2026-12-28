// mission_wire.h: one mission item <-> the MAVLink command numbers. Used by both ends of the link and by the plan files.
#pragma once
#include <cmath>
#include "mission.h"

namespace wire {
constexpr int NAV_WAYPOINT = 16, NAV_LOITER_TIME = 19, NAV_LAND = 21, CONDITION_YAW = 115, DO_JUMP = 177, DO_CHANGE_SPEED = 178, DO_GRIPPER = 211;

struct Item { int cmd = NAV_WAYPOINT;  float p1 = 0, p2 = 0; };     // the command number and the two parameters we use

inline Item to_item(const Waypoint& w) {
    switch (w.cmd) {
        case DoCmd::Speed:   return {DO_CHANGE_SPEED, 1, w.arg};                  // 1 = speed over the ground
        case DoCmd::Yaw:     return {CONDITION_YAW, w.arg, 0};                    // degrees from north
        case DoCmd::Release: return {DO_GRIPPER, 1, 0};                           // gripper 1, release
        case DoCmd::Jump:    return {DO_JUMP, w.arg, (float)w.times};             // item to go back to, how many times
        case DoCmd::None:    break;
    }
    return w.land ? Item{NAV_LAND, 0, 0} : Item{NAV_WAYPOINT, w.hold_s, 0};
}
// fills in cmd / arg / times / hold / land from a command. 0 = fine, -1 = not a command we fly, 1 or 2 = that parameter is out of range
inline int from_item(Item it, Waypoint& w) {
    const auto ok = [](float v, float lo, float hi) { return std::isfinite(v) && v >= lo && v <= hi; };
    switch (it.cmd) {
        case NAV_WAYPOINT:
        case NAV_LOITER_TIME: if (!ok(it.p1, 0, 600)) return 1;  w.hold_s = it.p1;  return 0;
        case NAV_LAND:        w.land = true;  return 0;
        case DO_CHANGE_SPEED: if (!ok(it.p2, 0.5f, 15)) return 2;  w.cmd = DoCmd::Speed;  w.arg = it.p2;  return 0;
        case CONDITION_YAW:   if (!ok(it.p1, 0, 360)) return 1;  w.cmd = DoCmd::Yaw;  w.arg = it.p1;  return 0;
        case DO_GRIPPER:      if (it.p2 != 0) return 2;  w.cmd = DoCmd::Release;  return 0;
        case DO_JUMP:         if (!ok(it.p1, 0, MISSION_MAX)) return 1;
                              if (!ok(it.p2, 1, 100)) return 2;
                              w.cmd = DoCmd::Jump;  w.arg = std::floor(it.p1);  w.times = (int)it.p2;  return 0;
        default:              return -1;
    }
}
}  // namespace wire
