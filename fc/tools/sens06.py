# sens06.py: piece M7c. link/mav_gcs.cpp: the "send me these messages" request now also names the 2nd and 3rd IMU and barometer
# (SCALED_IMU2 116, SCALED_IMU3 129, SCALED_PRESSURE2 137, SCALED_PRESSURE3 143). Checks first; changes nothing if the line is not found.
import shutil, sys
p = "link/mav_gcs.cpp"
s = open(p).read()
if "116, 129, 137, 143" in s:
    print("already patched"); sys.exit(0)
a = "static const int ids[] = {1, 24, 26, 27, 29, 33, 65, 74, 241};            // SYS_STATUS, GPS_RAW_INT, SCALED_IMU, RAW_IMU, SCALED_PRESSURE, GLOBAL_POSITION_INT, RC_CHANNELS, VFR_HUD, VIBRATION"
b = "static const int ids[] = {1, 24, 26, 27, 29, 33, 65, 74, 116, 129, 137, 143, 241};            // SYS_STATUS, GPS_RAW_INT, SCALED_IMU, RAW_IMU, SCALED_PRESSURE, GLOBAL_POSITION_INT, RC_CHANNELS, VFR_HUD, SCALED_IMU2, SCALED_IMU3, SCALED_PRESSURE2, SCALED_PRESSURE3, VIBRATION"
if s.count(a) != 1:
    print("the ids line was not found exactly once (is sens01.py done?); nothing changed"); sys.exit(1)
shutil.copy(p, p + ".bak_sens06")
open(p, "w").write(s.replace(a, b))
print("patched link/mav_gcs.cpp")
