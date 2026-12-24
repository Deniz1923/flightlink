#include "flightlink/sim/uav_model.hpp"

#include <algorithm>
#include <cmath>

namespace flightlink::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

double wrap_angle(double angle) noexcept {
    return std::atan2(std::sin(angle), std::cos(angle));
}

Vec3 clamp_norm(const Vec3& v, double max_norm) noexcept {
    const double n = norm(v);
    if (n > max_norm && n > 0.0) {
        return v * (max_norm / n);
    }
    return v;
}

}  // namespace

UavModel::UavModel(UavModelConfig config) : config_(config) {}

void UavModel::reset(const UavState& initial) {
    state_ = initial;
}

void UavModel::set_wind(const Vec3& wind_mps) {
    wind_mps_ = wind_mps;
}

void UavModel::step(double dt_s, const Vec3& target_velocity_mps) {
    if (dt_s <= 0.0) {
        return;
    }

    const Vec3 tracking_accel = (target_velocity_mps - state_.velocity_mps) * config_.velocity_response_inv_s;
    const Vec3 wind_accel = wind_mps_ * config_.wind_accel_gain_per_s;
    const Vec3 accel = clamp_norm(tracking_accel + wind_accel, config_.max_accel_mps2);

    const Vec3 previous_velocity = state_.velocity_mps;
    state_.position_m = state_.position_m + previous_velocity * dt_s + accel * (0.5 * dt_s * dt_s);
    state_.velocity_mps = previous_velocity + accel * dt_s;
    state_.accel_mps2 = accel;

    const double horizontal_speed = std::hypot(state_.velocity_mps.x, state_.velocity_mps.y);
    double yaw_rate = 0.0;
    if (horizontal_speed > 0.1) {
        const double desired_yaw = std::atan2(state_.velocity_mps.y, state_.velocity_mps.x);
        const double error = wrap_angle(desired_yaw - state_.yaw_rad);
        const double max_step = kPi * std::min(1.0, config_.yaw_response_inv_s * dt_s);
        const double yaw_step = std::clamp(error * std::min(1.0, config_.yaw_response_inv_s * dt_s), -max_step, max_step);
        state_.yaw_rad = wrap_angle(state_.yaw_rad + yaw_step);
        yaw_rate = yaw_step / dt_s;
    }
    state_.yaw_rate_rps = yaw_rate;
}

}  // namespace flightlink::sim
