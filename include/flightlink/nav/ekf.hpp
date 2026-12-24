#pragma once

#include <array>
#include <cstddef>

#include "flightlink/core/types.hpp"

namespace flightlink::nav {

struct EkfConfig {
    double accel_noise_stddev_mps2 = 0.2;
    double gyro_noise_stddev_rps = 0.01;
    double gps_pos_stddev_m = 1.5;
    double baro_alt_stddev_m = 0.4;
    double accel_bias_random_walk = 0.005;
    double initial_pos_stddev_m = 1.0;
    double initial_vel_stddev_mps = 0.5;
    double initial_yaw_stddev_rad = 0.1;
    double initial_accel_bias_stddev_mps2 = 0.1;
};

/// 9-state Extended Kalman Filter:
/// [px, py, pz, vx, vy, vz, yaw, bax, bay]
///
/// Prediction uses world-frame accelerometer/gyro samples; GPS updates the
/// position block (3-D) and the barometer updates altitude (1-D). Covariance
/// updates use the Joseph form for numerical stability.
class ExtendedKalmanFilter {
public:
    static constexpr std::size_t kStateDim = 9;

    explicit ExtendedKalmanFilter(EkfConfig config = {});

    void reset(const Vec3& initial_pos = {}, const Vec3& initial_vel = {}, double initial_yaw = 0.0);
    void predict(const SensorSample& imu, double dt_s);
    void update_gps(const Vec3& gps_pos_m);
    void update_baro(double baro_alt_m);

    [[nodiscard]] Vec3 position() const noexcept { return {x_[0], x_[1], x_[2]}; }
    [[nodiscard]] Vec3 velocity() const noexcept { return {x_[3], x_[4], x_[5]}; }
    [[nodiscard]] double yaw_rad() const noexcept { return x_[6]; }
    [[nodiscard]] Vec3 accel_bias_xy() const noexcept { return {x_[7], x_[8], 0.0}; }
    [[nodiscard]] std::array<double, kStateDim> covariance_diagonal() const noexcept;
    [[nodiscard]] const EkfConfig& config() const noexcept { return config_; }

private:
    using Matrix = std::array<std::array<double, kStateDim>, kStateDim>;

    EkfConfig config_;
    std::array<double, kStateDim> x_{};
    Matrix p_{};
};

}  // namespace flightlink::nav
