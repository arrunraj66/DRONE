#!/usr/bin/env python3
# tcp_check.py: a tiny ground station that only listens. Connects to a MAVLink TCP server and counts the messages.
#   python3 tools/tcp_check.py                  127.0.0.1:5760 for 4 seconds
#   python3 tools/tcp_check.py 5760 6
# It cuts the stream into MAVLink 2 frames by their length field. It does NOT check the CRC: it proves the pipe and the framing, nothing more.
import socket, sys, time
port = int(sys.argv[1]) if len(sys.argv) > 1 else 5760
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
NAMES = {0: "HEARTBEAT", 1: "SYS_STATUS", 22: "PARAM_VALUE", 24: "GPS_RAW_INT", 30: "ATTITUDE", 33: "GLOBAL_POSITION_INT",
         42: "MISSION_CURRENT", 74: "VFR_HUD", 77: "COMMAND_ACK", 141: "ALTITUDE", 147: "BATTERY_STATUS", 253: "STATUSTEXT"}
try:
    s = socket.create_connection(("127.0.0.1", port), timeout=2)
except OSError as e:
    print(f"cannot connect to 127.0.0.1:{port}: {e}");  sys.exit(1)
s.settimeout(0.2);  buf = bytearray();  seen = {};  junk = 0;  t0 = time.time()
while time.time() - t0 < secs:
    try:
        d = s.recv(4096)
        if not d: print("the server closed the connection");  break
        buf += d
    except socket.timeout:
        pass
    while buf:
        if buf[0] != 0xFD: del buf[0];  junk += 1;  continue
        if len(buf) < 12: break
        total = 12 + buf[1] + (13 if buf[2] & 1 else 0)
        if len(buf) < total: break
        mid = buf[7] | buf[8] << 8 | buf[9] << 16
        seen[mid] = seen.get(mid, 0) + 1;  del buf[:total]
print(f"listened {secs:.0f} s on 127.0.0.1:{port}")
for mid in sorted(seen): print(f"  {seen[mid]:5d} x {NAMES.get(mid, 'message ' + str(mid))}")
print(f"  bytes skipped between frames: {junk}")
sys.exit(0 if seen.get(0, 0) > 0 else 1)
