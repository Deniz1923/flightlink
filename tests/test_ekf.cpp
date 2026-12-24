#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>

#include "check.hpp"
#include "flightlink/nav/ekf.hpp"
#include "flightlink/sim/sensors.hpp"
#include "flightlink/sim/uav_model.hpp"

namespace {

using namespace flightlink;
using namespace flightlink::nav;
using namespace flightlink::sim;

double norm3(const Vec3& v) {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

void test_ekf_covariance_and_baro() {
    EkfConfig cfg{};
    cfg.initial_pos_stddev_m = 2.0;
    cfg.initial_vel_stddev_mps = 1.0;
    nav::ExtendedKalmanFilter ekf(cfg);
    ekf.reset({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
    const auto cov = ekf.covariance_diagonal();
    CHECK(cov[0] > 0.0 && cov[1] > 0.0 && cov[2] > 0.0);
    CHECK(cov[3] > 0.0 && cov[6] > 0.0 && cov[7] > 0.0 && cov[8] > 0.0);
    for (double c : cov) {
        CHECK(std::isfinite(c) && c > 0.0);
    }

    SensorSample zero_sample{};
    zero_sample.accel_mps2 = {0.0, 0.0, 0.0};
    zero_sample.gyro_rps = {0.0, 0.0, 0.0};
    ekf.predict(zero_sample, 0.01);
    const double var_before = ekf.covariance_diagonal()[2];
    for (int i = 0; i < 200; ++i) {
        ekf.predict(zero_sample, 0.01);
        ekf.update_baro(10.0);
    }
    CHECK_NEAR(ekf.position().z, 10.0, 0.5);
    CHECK(ekf.covariance_diagonal()[2] < var_before);
    for (double c : ekf.covariance_diagonal()) {
        CHECK(std::isfinite(c) && c >= 0.0);
    }
}

void test_ekf_tracking_and_gps_denied_drift() {
    constexpr double kDt = 0.01;
    constexpr int kTicks = 3000;  // 30 seconds

    UavModelConfig uav_cfg{};
    uav_cfg.velocity_response_inv_s = 2.0;
    uav_cfg.max_accel_mps2 = 8.0;
    UavModel uav(uav_cfg);
    UavState initial{};
    initial.position_m = {0.0, 0.0, 10.0};
    uav.reset(initial);

    SensorNoiseConfig scfg{};
    scfg.seed = 1234;
    scfg.gps_pos_stddev_m = 1.5;
    scfg.baro_alt_stddev_m = 0.4;
    scfg.accel_stddev_mps2 = 0.15;
    scfg.accel_bias_mps2 = {0.08, -0.05, 0.02};
    scfg.gyro_stddev_rps = 0.005;
    scfg.gyro_bias_rps = {0.0, 0.0, 0.002};
    SensorSuite sensors(scfg);

    EkfConfig ecfg{};
    ecfg.accel_noise_stddev_mps2 = 0.2;
    ecfg.gyro_noise_stddev_rps = 0.01;
    ecfg.gps_pos_stddev_m = 1.5;
    ecfg.baro_alt_stddev_m = 0.4;
    ecfg.accel_bias_random_walk = 0.005;
    ecfg.initial_pos_stddev_m = 1.0;
    ecfg.initial_vel_stddev_mps = 0.5;
    ecfg.initial_yaw_stddev_rad = 0.1;
    ecfg.initial_accel_bias_stddev_mps2 = 0.1;
    nav::ExtendedKalmanFilter ekf(ecfg);
    ekf.reset({0.0, 0.0, 10.0}, {0.0, 0.0, 0.0}, 0.0);

    double squared_error_on = 0.0;
    int count_on = 0;
    double max_drift_off = 0.0;
    for (int tick = 0; tick < kTicks; ++tick) {
        const double t = static_cast<double>(tick) * kDt;
        const bool gps_denied = (t >= 10.0 && t < 18.0);
        sensors.set_gps_denied(gps_denied);
        uav.step(kDt, {8.0, 0.0, 0.0});
        const auto sample = sensors.sample(static_cast<std::uint64_t>(t * 1e9), uav.state());

        ekf.predict(sample, kDt);
        if (sample.has_gps_fix && (tick % 20 == 0)) {
            ekf.update_gps(sample.gps_pos_m);
        }
        if (tick % 5 == 0) {
            ekf.update_baro(sample.baro_alt_m);
        }

        const Vec3 err = ekf.position() - uav.state().position_m;
        const double e = norm3(err);
        CHECK(std::isfinite(e));
        if (t >= 1.0 && !gps_denied) {
            squared_error_on += e * e;
            ++count_on;
        }
        if (gps_denied) {
            max_drift_off = std::max(max_drift_off, e);
        }
    }

    const double rmse_on = std::sqrt(squared_error_on / static_cast<double>(count_on));
    CHECK(count_on > 1000);
    CHECK(rmse_on < 1.2);
    CHECK(max_drift_off < 8.0);

    for (double c : ekf.covariance_diagonal()) {
        CHECK(std::isfinite(c) && c >= 0.0);
    }
    std::cout << "  EKF RMSE (GPS on)=" << rmse_on << " m, max drift (GPS off)=" << max_drift_off
              << " m\n";
}

}  // namespace

int main() {
    test_ekf_covariance_and_baro();
    test_ekf_tracking_and_gps_denied_drift();
    std::cout << "[PASS] nav.ekf (9-state covariance, baro/GPS updates, GPS-denied drift)\n";
    return 0;
}
