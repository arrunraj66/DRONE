# guard02.py: sitl refuses to start when another program already listens on its UDP port (two simulators at once feed the ground station
# a mix of two drones). link/udp_transport.h gets an optional 4th argument "exclusive". Checks first; changes nothing if an anchor is missing.
import shutil, sys
tp, sp = "link/udp_transport.h", "tools/sitl.cpp"
t = open(tp).read(); s = open(sp).read()
if "exclusive" in t:
    print("already patched"); sys.exit(0)
edits_t = [
 ("    UdpTransport(int listen_port, const std::string& peer_host, int peer_port) {\n",
  "    // exclusive: no other program may listen on listen_port (the simulator asks for this, so a second one cannot start by mistake)\n"
  "    UdpTransport(int listen_port, const std::string& peer_host, int peer_port, bool exclusive = false) {\n"),
 ("        int on = 1;  ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);\n",
  "        int on = 1;  if (!exclusive) ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);\n"),
]
edits_s = [
 ("        auto u = std::make_unique<UdpTransport>(listen_port, to_host, to_port);\n        if (!u->ok()) return 1;\n",
  "        auto u = std::make_unique<UdpTransport>(listen_port, to_host, to_port, true);\n"
  "        if (!u->ok()) { std::fprintf(stderr, \"sitl: UDP port %d is already in use: another simulator (or the viewer) is running. Stop it first:  pkill sitl\\n\", listen_port);  return 1; }\n"),
]
for txt, edits in ((t, edits_t), (s, edits_s)):
    for a, b in edits:
        if txt.count(a) != 1:
            print("anchor not found exactly once:\n  " + a.strip()[:70] + "\nnothing changed"); sys.exit(1)
shutil.copy(tp, tp + ".bak_guard02"); shutil.copy(sp, sp + ".bak_guard02")
for a, b in edits_t: t = t.replace(a, b)
for a, b in edits_s: s = s.replace(a, b)
open(tp, "w").write(t); open(sp, "w").write(s)
print("patched link/udp_transport.h and tools/sitl.cpp")
