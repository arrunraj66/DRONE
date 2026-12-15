#include "attitude_ctrl.h"
#include <algorithm>

Vec3 AttitudeController::update(Quat q_est, Quat q_target) const {
    Vec3 e = attitude_error(q_est, q_target);                    // which way and how far to turn
    auto limit = [](double v, double m) { return std::max(-m, std::min(m, v)); };
    return {limit(p_.roll_angle_p  * e.x, p_.max_roll_rate),     // bigger error = faster turn, but never above the limit
            limit(p_.pitch_angle_p * e.y, p_.max_pitch_rate),
            limit(p_.yaw_angle_p   * e.z, p_.max_yaw_rate)};
}
