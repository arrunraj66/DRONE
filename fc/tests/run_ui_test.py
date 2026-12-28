#!/usr/bin/env python3
"""Runs the flight viewer on a script (see viewer/script.h) and checks the "# expect" lines of that script.

usage: run_ui_test.py <flight_viewer> <script.txt>
Exit code 0 = pass, 1 = fail, 77 = skipped (no display, or DRONE_CUBE_NO_UI_TESTS is set).
The viewer is given a private HOME, so no settings, profiles or logs of the real user are touched,
and a script feeds Dear ImGui's own input queue: nothing is sent to the desktop.
"""
import os, re, subprocess, sys, tempfile

def main():
    if len(sys.argv) != 3:
        print(__doc__);  return 1
    exe, script = sys.argv[1], sys.argv[2]
    if os.environ.get("DRONE_CUBE_NO_UI_TESTS"):
        print("skipped: DRONE_CUBE_NO_UI_TESTS is set");  return 77
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        print("skipped: no display (run under xvfb-run to include this test)");  return 77
    expects, rejects = [], []
    for line in open(script):
        m = re.match(r"#\s*(expect|reject)\s+(\S+)\s+(.*\S)\s*$", line)
        if m:
            (expects if m.group(1) == "expect" else rejects).append((m.group(2), m.group(3)))
    with tempfile.TemporaryDirectory() as home:
        env = dict(os.environ, HOME=home, XDG_CONFIG_HOME="", XDG_DATA_HOME="", XDG_CACHE_HOME="",
                   VIEWER_SIZE="1280x800", VIEWER_SCRIPT=os.path.abspath(script), DRONE_CUBE_SILENT_AUDIO="1")
        for k in ("XDG_CONFIG_HOME", "XDG_DATA_HOME", "XDG_CACHE_HOME"):
            env.pop(k)
        try:
            p = subprocess.run([exe], cwd=os.path.dirname(os.path.abspath(exe)), env=env, capture_output=True, text=True, timeout=400)
        except subprocess.TimeoutExpired:
            print("FAIL: the viewer did not finish in 400 s");  return 1
        out = p.stdout
    logs = {}
    for line in out.splitlines():
        if line.startswith("LOG "):
            parts = line.split(" ", 2)
            logs[parts[1]] = parts[2] if len(parts) > 2 else ""
    if not logs:
        print("FAIL: the viewer printed no LOG lines (exit code %d)\n%s" % (p.returncode, p.stderr[-800:]));  return 1
    bad = 0
    for label, text in expects:
        ok = label in logs and text in logs[label]
        print("  %s  %-12s contains  %s" % ("PASS" if ok else "FAIL", label, text))
        if not ok:
            bad += 1
            print("        got: %s" % logs.get(label, "(no such LOG line)"))
    for label, text in rejects:
        ok = label in logs and text not in logs[label]
        print("  %s  %-12s lacks      %s" % ("PASS" if ok else "FAIL", label, text))
        bad += 0 if ok else 1
    print("\n%d checks, %d failed" % (len(expects) + len(rejects), bad))
    return 1 if bad else 0

sys.exit(main())
