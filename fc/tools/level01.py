# tools/level01.py: while the drone rests on the ground, level the estimate from the accelerometer and learn the gyro offset.
import shutil, sys
H, C, F = "vehicle/quad/est.h", "vehicle/quad/est.cpp", "vehicle/quad/flight.cpp"
text = {p: open(p, encoding="utf-8").read() for p in (H, C, F)}
if "ground_tilt_gain" in text[H]:
    sys.exit("already patched")
def swap(p, old, new):
    if text[p].count(old) != 1:
        sys.exit("STOP, nothing changed: did not find exactly once in %s: %s" % (p, old[:60]))
    text[p] = text[p].replace(old, new)

swap(H, "    double accel_gate = 0.25;",
        "    double ground_tilt_gain = 1.0;   // the same two, used only while resting on the ground, where the\n"
        "    double ground_bias_gain = 0.3;   // accelerometer can be trusted\n"
        "    double accel_gate = 0.25;")
swap(H, "void update(const ImuSample& imu);               // call once per IMU sample",
        "void update(const ImuSample& imu, bool resting = false);   // call once per IMU sample")
swap(C, "void AttitudeEstimator::update(const ImuSample& imu) {", "void AttitudeEstimator::update(const ImuSample& imu, bool resting) {")
swap(C, "    bias_ = bias_ - p_.bias_gain * dt * e;\n    Vec3 w = imu.gyro - bias_ + p_.tilt_gain * e;",
        "    const double kp = resting ? std::max(p_.tilt_gain, p_.ground_tilt_gain) : p_.tilt_gain;\n"
        "    const double ki = resting ? std::max(p_.bias_gain, p_.ground_bias_gain) : p_.bias_gain;\n"
        "    bias_ = bias_ - ki * dt * e;\n    Vec3 w = imu.gyro - bias_ + kp * e;")
swap(F, "    est_.update(imu);\n",
        "    // Resting: motors off or only idling, and not being turned. (In the air the accelerometer is fooled by thrust.)\n"
        "    const bool resting = (!armed_ || waiting_) && norm(imu.gyro) < 0.15;\n"
        "    est_.update(imu, resting);\n")
for p, t in text.items():
    shutil.copy(p, p + ".bak_level01")
    open(p, "w", encoding="utf-8").write(t)
    print("patched", p)
