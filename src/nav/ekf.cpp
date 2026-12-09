#include "flightlink/nav/ekf.hpp"

namespace flightlink::nav {

void ExtendedKalmanFilter::reset(const Vec3& initial_pos, const Vec3& initial_vel) {
    x_.fill(0.0);
    x_[0] = initial_pos.x;
    x_[1] = initial_pos.y;
    x_[2] = initial_pos.z;
    x_[3] = initial_vel.x;
    x_[4] = initial_vel.y;
    x_[5] = initial_vel.z;
}

void ExtendedKalmanFilter::predict(const SensorSample& imu, double dt_s) {
    // Phase 2 TODO: Full 9x9 covariance P propagation, Jacobian F, and process noise Q.
    x_[0] += x_[3] * dt_s + 0.5 * (imu.accel_mps2.x - x_[7]) * dt_s * dt_s;
    x_[1] += x_[4] * dt_s + 0.5 * (imu.accel_mps2.y - x_[8]) * dt_s * dt_s;
    x_[2] += x_[5] * dt_s + 0.5 * imu.accel_mps2.z * dt_s * dt_s;
    x_[3] += (imu.accel_mps2.x - x_[7]) * dt_s;
    x_[4] += (imu.accel_mps2.y - x_[8]) * dt_s;
    x_[5] += imu.accel_mps2.z * dt_s;
}

void ExtendedKalmanFilter::update_gps(const Vec3& gps_pos_m) {
    // Phase 2 TODO: Replace fixed gain with Kalman gain K = P * H^T * (H * P * H^T + R)^-1.
    constexpr double kGain = 0.35;
    x_[0] += kGain * (gps_pos_m.x - x_[0]);
    x_[1] += kGain * (gps_pos_m.y - x_[1]);
    x_[2] += kGain * (gps_pos_m.z - x_[2]);
}

void ExtendedKalmanFilter::update_baro(double baro_alt_m) {
    constexpr double kGain = 0.25;
    x_[2] += kGain * (baro_alt_m - x_[2]);
}

}  // namespace flightlink::nav
