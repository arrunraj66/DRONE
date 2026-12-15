#include "rate.h"
#include <algorithm>

Vec3 RateController::update(Vec3 target, Vec3 gyro, double dt) {
    Vec3 e = target - gyro;                                          // the gap: wanted turning rate minus real turning rate
    auto clamp = [&](double v) { return std::max(-p_.i_limit, std::min(p_.i_limit, v)); };
    integ_.x = clamp(integ_.x + p_.roll_rate_i  * e.x * dt);         // the I part grows while the gap lasts, but is capped
    integ_.y = clamp(integ_.y + p_.pitch_rate_i * e.y * dt);
    integ_.z = clamp(integ_.z + p_.yaw_rate_i   * e.z * dt);
    return {p_.roll_rate_p  * e.x + integ_.x,                        // push = P part + I part
            p_.pitch_rate_p * e.y + integ_.y,
            p_.yaw_rate_p   * e.z + integ_.z};
}
