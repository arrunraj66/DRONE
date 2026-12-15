#!/usr/bin/env python3
# ptybridge: a pretend serial cable made of two pseudo-terminals (piece 44). For trying --serial without any hardware.
# It prints two port names; whatever is written to one comes out of the other. Leave it running, and in two more
# terminals start   ./build/sitl --serial <first name>   and   ./build/gcs --serial <second name>.
# (The same thing can be done with  socat -d -d pty,raw,echo=0 pty,raw,echo=0 .)
import os, pty, select, tty
a_master, a_slave = pty.openpty();  b_master, b_slave = pty.openpty()
for fd in (a_slave, b_slave): tty.setraw(fd)
print("port A:", os.ttyname(a_slave));  print("port B:", os.ttyname(b_slave));  print("(Ctrl-C to stop)", flush=True)
try:
    while True:
        r, _, _ = select.select([a_master, b_master], [], [], 1.0)
        for fd in r:
            try: data = os.read(fd, 4096)
            except OSError: continue
            if data: os.write(b_master if fd == a_master else a_master, data)
except KeyboardInterrupt:
    pass
