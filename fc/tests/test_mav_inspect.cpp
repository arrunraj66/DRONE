// test_mav_inspect: the message inspector (piece M6): decode any MAVLink message into fields, and count messages, rates and lost packets. No window.
#include <cmath>
#include <cstdio>
#include <string>
#include "check.h"
#include "mav_inspect.h"
#include "mav_gcs.h"

static std::string field(const std::vector<std::pair<std::string, std::string>>& v, const char* name) {
    for (const auto& p : v) if (p.first == name) return p.second;
    return "(missing)";
}
static void send(MemWire& w, const mavlink_message_t& m) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];  const uint16_t n = mavlink_msg_to_send_buffer(buf, &m);  w.a.send(buf, n);
}
static void send_dropped(MemWire& w, const mavlink_message_t& m) { (void)w;  (void)m; }       // a message that never arrives

int main() {
    std::printf("-- decoding\n");
    mavlink_message_t m;
    mavlink_msg_attitude_pack_chan(7, 1, MAVLINK_COMM_1, &m, 1234, 0.5f, -0.25f, 1.0f, 0.1f, 0.2f, 0.3f);
    const auto f = mavinspect::fields(m.msgid, (const uint8_t*)_MAV_PAYLOAD(&m), m.len);
    CHECK(std::string(mavinspect::name_of(m.msgid)) == "ATTITUDE", "the message name is found from its id");
    CHECK(f.size() == 7 && field(f, "time_boot_ms") == "1234" && field(f, "roll") == "0.5" && field(f, "pitch") == "-0.25", "ATTITUDE: seven fields with the right numbers");
    char ready[50] = "Ready to arm";                       // the packer always copies 50 characters, so give it 50
    mavlink_msg_statustext_pack_chan(7, 1, MAVLINK_COMM_1, &m, MAV_SEVERITY_INFO, ready, 0, 0);
    const auto g = mavinspect::fields(m.msgid, (const uint8_t*)_MAV_PAYLOAD(&m), m.len);
    CHECK(field(g, "text") == "Ready to arm" && field(g, "severity") == "6", "a text field shows as text, an enum as its number");
    mavlink_msg_heartbeat_pack_chan(7, 1, MAVLINK_COMM_1, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, 81, 5, MAV_STATE_ACTIVE);
    const auto h = mavinspect::fields(m.msgid, (const uint8_t*)_MAV_PAYLOAD(&m), m.len);
    CHECK(field(h, "custom_mode") == "5" && field(h, "base_mode") == "81" && field(h, "type") == "2", "HEARTBEAT: integers of different sizes");
    const uint8_t two[] = {0x01, 0x00, 0x00, 0x00};                                            // a payload cut short (MAVLink 2): the rest reads as zero
    const auto cut = mavinspect::fields(MAVLINK_MSG_ID_SYS_STATUS, two, sizeof two);
    CHECK(cut.size() > 3 && field(cut, "onboard_control_sensors_present") == "1" && field(cut, "load") == "0", "a payload cut short is read with zeros for the missing end");
    CHECK(mavinspect::fields(65000, two, 4).empty() && std::string(mavinspect::name_of(65000)) == "(unknown message)", "an unknown message id gives no fields, not a crash");
    CHECK(mavinspect::hex(two, 4) == "01 00 00 00" && mavinspect::hex(two, 4, 2) == "01 00 ...", "hex dump, cut at the limit");
    std::printf("-- counting\n");
    MemWire w;  GcsLink gcs(w.b);  gcs.set_heartbeat(false);
    uint64_t t = 1000000;
    for (int i = 0; i < 12; ++i) {                                  // twelve heartbeats from the drone, one every 0.25 s, then one attitude
        mavlink_msg_heartbeat_pack_chan(1, 1, MAVLINK_COMM_2, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, 81, 0, MAV_STATE_ACTIVE);
        send(w, m);  gcs.poll(t);  t += 250000;
    }
    mavlink_msg_attitude_pack_chan(1, 1, MAVLINK_COMM_2, &m, 5, 0.1f, 0.2f, 0.3f, 0, 0, 0);
    send(w, m);  gcs.poll(t);
    const auto& st = gcs.msg_stats();
    CHECK(st.size() == 2 && st[0].id == MAVLINK_MSG_ID_HEARTBEAT && st[0].count == 12 && st[1].id == MAVLINK_MSG_ID_ATTITUDE && st[1].count == 1, "two kinds seen, 12 heartbeats and 1 attitude counted");
    CHECK(std::fabs(st[0].rate_hz - 4.0) < 0.6, "the heartbeat rate comes out near 4 per second");
    CHECK((int)st[1].payload.size() == st[1].len && st[1].len > 0 && st[1].sysid == 1 && gcs.messages_total() == 13, "the newest payload and the sender are kept; the total is 13");
    CHECK(gcs.lost_packets() == 0 && gcs.bytes_per_s() > 10, "no packets lost when the sequence numbers run on; some bytes per second");
    std::printf("-- lost packets\n");
    gcs.clear_stats();
    CHECK(gcs.msg_stats().empty() && gcs.messages_total() == 0, "clear_stats empties the table");
    for (int i = 0; i < 5; ++i) {
        mavlink_msg_heartbeat_pack_chan(1, 1, MAVLINK_COMM_2, &m, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, 81, 0, MAV_STATE_ACTIVE);
        if (i == 2) send_dropped(w, m); else send(w, m);          // number 2 of 5 never arrives
        gcs.poll(t);  t += 100000;
    }
    CHECK(gcs.lost_packets() == 1 && gcs.msg_stats()[0].count == 4, "one packet missing in the middle is counted as 1 lost");
    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
