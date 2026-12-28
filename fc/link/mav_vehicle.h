// mav_vehicle.h: the drone's side of the MAVLink conversation (piece 39).
//
// Out: a heartbeat, attitude, position and battery, at fixed rates.
// In:  arm, disarm, take off, land, "tell me your numbers", "change this number", "save them".
//
// It looks at the Flight and the Hal (both flight-side things) and at a small struct of extras that only the
// owner knows: where on earth we are, and what the battery says. In the simulator the owner fills those from
// the simulated world; on the real board it fills them from the GPS and the power module. This file never
// knows which.
#pragma once
#include <cstdint>
#include <deque>
#include <string>
#include <vector>
#include "flight.h"
#include "hal.h"
#include "transport.h"
#include "vec3.h"

struct LinkExtras {
    double lat_deg = 0, lon_deg = 0, alt_msl_m = 0;      // where on earth
    Vec3   vel_ned;                                      // m/s over the ground (north, east, down)
    double volts = 0, amps = 0;                          // battery. volts = 0 means "no battery information"
    double remaining_pct = -1;                           // -1 = unknown
};

class MavVehicle {
public:
    // sysid: which vehicle we are (1 is normal). params_path: where "save" writes (empty = saving refused).
    MavVehicle(Transport& wire, int sysid = 1, std::string params_path = "");

    // SIMULATOR ONLY: how "hold the drone like this" (MAV_CMD_USER_1) reaches the simulator. Left empty on a real board.
    void (*sim_pose)(void* who, int what, double roll_deg, double pitch_deg) = nullptr;
    void* sim_pose_who = nullptr;

    // Call once per flight tick (cheap: most calls do nothing). Reads what arrived, sends what is due.
    void service(Flight& flight, Hal& hal, const LinkExtras& extra);

    int  sysid() const { return sysid_; }
    long messages_sent() const { return sent_; }
    long messages_received() const { return received_; }
    long bad_packets() const { return bad_; }            // messages that arrived damaged (failed their checksum)

private:
    void handle(Flight& flight, const void* msg);       // msg is a mavlink_message_t (kept out of this header)
    void say(int severity, const std::string& text);
    void send_msg(const void* mavlink_message);         // a mavlink_message_t, kept out of this header
    std::string prearm_reason(const Flight& f) const;      // empty = fit to fly
    void request_item(int seq);                         // mission upload: "send me item seq"
    Transport& wire_;
    int sysid_;
    std::string params_path_;
    long sent_ = 0, received_ = 0, bad_ = 0;
    uint64_t next_hb_ = 0, next_sys_ = 0, next_att_ = 0, next_pos_ = 0, next_home_ = 0, next_tgt_ = 0, next_sens_ = 0;
    bool prev_gps_ok_ = false, had_gps_ = false;
    int  param_next_ = -1;                               // -1 = not sending the list; else the index to send next
    bool have_prev_ = false, prev_armed_ = false;
    int  prev_mode_ = -1, prev_pmode_ = 0;
    // mission upload in progress (the ground station sends a count, we ask for the items one at a time)
    std::vector<Waypoint> up_;
    int up_type_ = 0, corners_left_ = 0;  GeoFence up_fence_;  RallyList up_rally_;     // 0 = mission, 1 = fence, 2 = rally
    long prev_release_ = 0;
    bool up_active_ = false;  int up_count_ = 0, up_next_ = 0, up_tries_ = 0, up_sys_ = 0, up_comp_ = 0;
    uint64_t up_last_us_ = 0, now_us_ = 0, next_cur_ = 0;
    long prev_reached_ = 0;  bool prev_mission_running_ = false;
    LinkExtras last_x_;  std::string prev_prearm_ = "?";  long prev_failsafe_ = 0;
    uint64_t last_rx_us_ = 0;  bool rx_seen_ = false, prev_batt_low_ = false;     // when the ground station was last heard
    struct Pending { int severity; std::string text; };
    std::deque<Pending> texts_;
};
