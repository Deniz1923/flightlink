#pragma once

#include <array>

#include "flightlink/core/types.hpp"

namespace flightlink::nav {

/// 9-state EKF: [px, py, pz, vx, vy, vz, yaw, bax, bay] (Phase 2).
class ExtendedKalmanFilter {
public:
    static constexpr std::size_t kStateDim = 9;

    void reset(const Vec3& initial_pos = {}, const Vec3& initial_vel = {});
    void predict(const SensorSample& imu, double dt_s);
    void update_gps(const Vec3& gps_pos_m);
    void update_baro(double baro_alt_m);

    [[nodiscard]] Vec3 position() const noexcept { return {x_[0], x_[1], x_[2]}; }
    [[nodiscard]] Vec3 velocity() const noexcept { return {x_[3], x_[4], x_[5]}; }
    [[nodiscard]] double yaw_rad() const noexcept { return x_[6]; }

private:
    std::array<double, kStateDim> x_{};
};

}  // namespace flightlink::nav
