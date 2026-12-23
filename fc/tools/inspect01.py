# inspect01.py: piece M6. link/mav_gcs.h and link/mav_gcs.cpp: the ground-station link now counts every MAVLink message that arrives
# (per message type: how many, how often, the newest bytes), the bytes per second, and the packets lost (gaps in the sequence numbers).
# Checks first; changes nothing if an anchor is missing or appears twice. Put link/mav_inspect.h in place first (the window needs it).
import shutil, sys
hp, cp = "link/mav_gcs.h", "link/mav_gcs.cpp"
h = open(hp).read(); c = open(cp).read()
if "msg_stats" in h:
    print("already patched"); sys.exit(0)
eh = [
 ("#include <string>\n#include <vector>\n#include \"mission.h\"\n", "#include <string>\n#include <utility>\n#include <vector>\n#include \"mission.h\"\n"),
 ("class GcsLink {\n",
  "// what the link has seen of one kind of message (piece M6): the page \"LINK\" lists these\n"
  "struct MsgStat {\n"
  "    uint32_t id = 0;  uint8_t sysid = 0, compid = 0;\n"
  "    long count = 0;  double rate_hz = 0;                   // rate: measured over the last second or more\n"
  "    uint64_t last_us = 0;  int len = 0;  int seq = 0;      // when the newest one arrived (the ground station's clock), its payload size and sequence number\n"
  "    std::vector<uint8_t> payload;                          // the newest one's payload (MAVLink 2 may have cut trailing zeros)\n"
  "    long win_count = 0;  uint64_t win_us = 0;\n"
  "};\n\nclass GcsLink {\n"),
 ("    long bad_packets() const { return bad_; }\n",
  "    long bad_packets() const { return bad_; }\n"
  "    const std::vector<MsgStat>& msg_stats() const { return stats_; }      // one entry per (message id, sender), in order of first arrival\n"
  "    long messages_total() const { return msgs_total_; }\n"
  "    long lost_packets() const { return lost_; }                           // gaps in the sequence numbers: radio loss, or TWO senders sharing one number\n"
  "    double bytes_per_s() const { return bytes_rate_; }\n"
  "    void clear_stats() { stats_.clear();  seqs_.clear();  lost_ = 0;  msgs_total_ = 0;  bytes_total_ = 0;  bytes_rate_ = 0;  bytes_win_start_ = 0;  bytes_win_us_ = 0; }\n"),
 ("    void command(int cmd, float p1 = 0, float p2 = 0, float p7 = 0);\n",
  "    void command(int cmd, float p1 = 0, float p2 = 0, float p7 = 0);\n    void note_message(const void* mavlink_message, uint64_t now_us);\n"),
 ("    long bad_ = 0;\n",
  "    long bad_ = 0;\n"
  "    std::vector<MsgStat> stats_;  std::vector<std::pair<int, int>> seqs_;  long lost_ = 0, msgs_total_ = 0;\n"
  "    uint64_t bytes_total_ = 0, bytes_win_start_ = 0, bytes_win_us_ = 0;  double bytes_rate_ = 0;\n"),
]
ec = [
 ("void GcsLink::poll(uint64_t now_us) {\n",
  "void GcsLink::note_message(const void* mm, uint64_t now_us) {\n"
  "    const mavlink_message_t& m = *(const mavlink_message_t*)mm;\n"
  "    bytes_total_ += mavlink_msg_get_send_buffer_length(&m);  ++msgs_total_;\n"
  "    const int key = (m.sysid << 8) | m.compid;\n"
  "    bool known = false;\n"
  "    for (auto& s : seqs_) if (s.first == key) { lost_ += (uint8_t)(m.seq - s.second - 1);  s.second = m.seq;  known = true; }\n"
  "    if (!known) seqs_.push_back({key, (int)m.seq});\n"
  "    MsgStat* st = nullptr;\n"
  "    for (auto& s : stats_) if (s.id == m.msgid && s.sysid == m.sysid && s.compid == m.compid) st = &s;\n"
  "    if (!st) { stats_.push_back(MsgStat());  st = &stats_.back();  st->id = m.msgid;  st->sysid = m.sysid;  st->compid = m.compid;  st->win_us = now_us; }\n"
  "    ++st->count;  ++st->win_count;  st->last_us = now_us;  st->len = m.len;  st->seq = m.seq;\n"
  "    const uint8_t* pl = (const uint8_t*)_MAV_PAYLOAD(&m);  st->payload.assign(pl, pl + m.len);\n"
  "    if (now_us - st->win_us >= 1000000) { st->rate_hz = (double)st->win_count * 1e6 / (double)(now_us - st->win_us);  st->win_count = 0;  st->win_us = now_us; }\n"
  "    if (bytes_win_us_ == 0) { bytes_win_us_ = now_us;  bytes_win_start_ = bytes_total_; }\n"
  "    else if (now_us - bytes_win_us_ >= 1000000) { bytes_rate_ = (double)(bytes_total_ - bytes_win_start_) * 1e6 / (double)(now_us - bytes_win_us_);  bytes_win_us_ = now_us;  bytes_win_start_ = bytes_total_; }\n"
  "}\n\nvoid GcsLink::poll(uint64_t now_us) {\n"),
 ("            if (r != MAVLINK_FRAMING_OK) continue;\n",
  "            if (r != MAVLINK_FRAMING_OK) continue;\n            note_message(&m, now_us);\n"),
]
for txt, edits in ((h, eh), (c, ec)):
    for a, b in edits:
        if txt.count(a) != 1:
            print("anchor not found exactly once:\n  " + a.strip()[:70] + "\nnothing changed"); sys.exit(1)
shutil.copy(hp, hp + ".bak_inspect01"); shutil.copy(cp, cp + ".bak_inspect01")
for a, b in eh: h = h.replace(a, b)
for a, b in ec: c = c.replace(a, b)
open(hp, "w").write(h); open(cp, "w").write(c)
print("patched link/mav_gcs.h and link/mav_gcs.cpp")
