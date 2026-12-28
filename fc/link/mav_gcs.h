// mav_gcs.h: the ground station's side of the MAVLink conversation (piece 39).
// It keeps the newest numbers the drone has sent, and sends commands. It draws nothing: the window (gcs/gcs.cpp)
// and the tests both use it the same way.
#pragma once
#include <cstdint>
#include <deque>
#include <string>
#include <utility>
#include <vector>
#include "callouts.h"
#include "geofence.h"
#include "mission.h"
#include "transport.h"

struct VehicleState {
    bool     seen = false;                     // a heartbeat has arrived at least once
    uint64_t last_heartbeat_us = 0;            // the ground station's own clock
    int      sysid = 0;
    bool     armed = false;
    uint32_t custom_mode = 0;                  // Flight::Mode as a number
    float    roll = 0, pitch = 0, yaw = 0;     // radians
    float    rollspeed = 0, pitchspeed = 0, yawspeed = 0;
    double   lat_deg = 0, lon_deg = 0, alt_msl_m = 0;
    float    rel_alt_m = 0;                    // height above where it started: the number the drone flies by
    float    vn = 0, ve = 0, vd = 0;           // m/s
    float    heading_deg = 0;
    float    volts = 0, amps = 0;  int remaining_pct = -1;
    bool     baro_ok = false, gps_ok = false, prearm_ok = false;     // prearm_ok: the drone says it is fit to arm
    bool     have_home = false;  double home_lat_deg = 0, home_lon_deg = 0, home_alt_m = 0;     // (0, 0) of the drone's map
    bool     have_target = false; double target_lat_deg = 0, target_lon_deg = 0;             // where it is trying to go
    long     n_heartbeat = 0, n_attitude = 0, n_position = 0, n_sys = 0;
};
struct ParamEntry { std::string name;  float value = 0;  int index = 0; };
// the mission as the ground station knows it: what is being sent or fetched, and how it ended
struct MissionLink {
    enum Phase { Idle, Uploading, Downloading } phase = Idle;
    int  last_result = -1;            // MAV_MISSION_RESULT of the last upload / clear: 0 = accepted, -2 = no answer
    long result_serial = 0;           // counts up each time last_result is set
    std::vector<Waypoint> items;      // what the drone said its mission is (after a download)
    long download_serial = 0;         // counts up each time a download finishes
    int  current = 0, total = 0;      // MISSION_CURRENT: the item being flown, and how many items the drone holds
    int  state = 0;                   // MISSION_STATE: 1 no mission, 2 not started, 3 active, 5 complete
    long reached_serial = 0;  int reached_seq = -1;
};
struct AckEntry { int command = 0;  int result = -1;  long serial = 0; };    // serial counts up with every ack

// what the link has seen of one kind of message (piece M6): the page "LINK" lists these
struct MsgStat {
    uint32_t id = 0;  uint8_t sysid = 0, compid = 0;
    long count = 0;  double rate_hz = 0;                   // rate: measured over the last second or more
    uint64_t last_us = 0;  int len = 0;  int seq = 0;      // when the newest one arrived (the ground station's clock), its payload size and sequence number
    std::vector<uint8_t> payload;                          // the newest one's payload (MAVLink 2 may have cut trailing zeros)
    long win_count = 0;  uint64_t win_us = 0;
};

class GcsLink {
public:
    explicit GcsLink(Transport& wire) : wire_(wire) {}
    void poll(uint64_t now_us);                          // read everything that has arrived (and say "I am here" once a second)
    void set_heartbeat(bool on) { hb_on_ = on; }         // tests: go quiet, as if the radio had failed

    // commands. Each one sends a message; the answer arrives later as an ack (see last_ack()).
    void arm();   void disarm(bool force = false);
    void takeoff(float height_m);   void land();
    void hold_position();                                // stay where you are
    void go_to(double lat_deg, double lon_deg, float height_m = -1);     // fly to a spot; height < 0 = keep the height
    void upload_mission(const std::vector<Waypoint>& w);   // send a list (the answer arrives as mission().last_result)
    void upload_fence(const GeoFence& f);                // sent after whatever is still being sent
    void upload_rally(const RallyList& r);
    void set_home(double lat_deg, double lon_deg);       // where "return home" goes
    void return_home();
    void release_load();                                 // open the servo / gripper
    void sim_pose(int what, float roll_deg, float pitch_deg);   // SIMULATOR ONLY: 0 let go, 1 hold this attitude, 2 turn every way
    void download_mission();                             // ask for the drone's list (arrives as mission().items)
    void clear_mission();
    void start_mission(int first = 0);
    void request_sensor_streams();                       // ask the board to send IMU, pressure, GPS, vibration and radio messages (done by itself for a board that is not ours)
    void request_params();                               // ask for the whole list; they arrive one at a time
    void set_param(const std::string& name, float value);
    void save_params();

    const VehicleState& state() const { return st_; }
    bool link_ok(uint64_t now_us) const { return st_.seen && now_us - st_.last_heartbeat_us < 3000000; }
    const AckEntry& last_ack() const { return ack_; }
    const MissionLink& mission() const { return ms_; }
    const std::vector<ParamEntry>& params() const { return params_; }
    int  params_expected() const { return params_expected_; }
    std::deque<std::string>& log() { return log_; }      // newest text last
    const std::vector<callouts::Text>& texts() const { return texts_; }      // the drone's newest messages, numbered
    static const char* mode_name(uint32_t custom_mode);          // height part: "hold height", ...
    static const char* pos_name(uint32_t custom_mode);           // position part: "holding position", ...
    long bad_packets() const { return bad_; }
    const std::vector<MsgStat>& msg_stats() const { return stats_; }      // one entry per (message id, sender), in order of first arrival
    long messages_total() const { return msgs_total_; }
    long lost_packets() const { return lost_; }                           // gaps in the sequence numbers: radio loss, or TWO senders sharing one number
    double bytes_per_s() const { return bytes_rate_; }
    void clear_stats() { stats_.clear();  seqs_.clear();  lost_ = 0;  msgs_total_ = 0;  bytes_total_ = 0;  bytes_rate_ = 0;  bytes_win_start_ = 0;  bytes_win_us_ = 0; }
private:
    void command(int cmd, float p1 = 0, float p2 = 0, float p7 = 0);
    void note_message(const void* mavlink_message, uint64_t now_us);
    void send_msg(const void* m);
    void send_up_count();  void send_up_item(int seq);  void send_download_request(int seq);
    Transport& wire_;
    VehicleState st_;
    AckEntry ack_;
    std::vector<ParamEntry> params_;
    int params_expected_ = 0;
    std::deque<std::string> log_;
    std::vector<callouts::Text> texts_;  long text_serial_ = 0;
    long bad_ = 0;
    bool streams_asked_ = false;
    std::vector<MsgStat> stats_;  std::vector<std::pair<int, int>> seqs_;  long lost_ = 0, msgs_total_ = 0;
    uint64_t bytes_total_ = 0, bytes_win_start_ = 0, bytes_win_us_ = 0;  double bytes_rate_ = 0;
    MissionLink ms_;
    bool hb_on_ = true;  uint64_t next_hb_ = 0;
    struct UpItem { int cmd = 0, frame = 0;  float p1 = 0, p2 = 0, z = 0;  double lat = 0, lon = 0; };
    struct Upload { int type = 0;  std::vector<UpItem> items; };     // 0 = mission, 1 = fence, 2 = rally
    void begin_upload(Upload u);
    std::deque<Upload> waiting_;  std::vector<UpItem> up_;  int up_type_ = 0;
    int tx_next_ = 0, tries_ = 0, dl_count_ = 0;  uint64_t now_us_ = 0, last_tx_us_ = 0;
};
