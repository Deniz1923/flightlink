#include <cmath>
#include <cstdint>
#include <iostream>

#include "check.hpp"
#include "flightlink/core/types.hpp"
#include "flightlink/sim/sensors.hpp"
#include "flightlink/sim/uav_model.hpp"
#include "flightlink/sim/waypoint_follower.hpp"

namespace {

using namespace flightlink;
using namespace flightlink::sim;

void test_uav_model_kinematics() {
    UavModelConfig cfg{};
    cfg.velocity_response_inv_s = 2.0;
    cfg.max_accel_mps2 = 8.0;
    cfg.wind_accel_gain_per_s = 0.5;
    UavModel model(cfg);
    UavState initial{};
    initial.position_m = {0.0, 0.0, 10.0};
    model.reset(initial);

    for (int i = 0; i < 500; ++i) {
        model.step(0.01, {10.0, 0.0, 0.0});
        CHECK(std::isfinite(model.state().position_m.x));
        const auto& a = model.state().accel_mps2;
        CHECK(std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z) <= 8.0 + 1e-9);
    }
    CHECK(model.state().velocity_mps.x > 9.5);
    CHECK(model.state().velocity_mps.x <= 10.01);
    CHECK(model.state().position_m.x > 35.0);
    CHECK_NEAR(model.state().position_m.z, 10.0, 1e-9);
    CHECK_NEAR(model.state().yaw_rad, 0.0, 1e-6);
}

void test_uav_model_wind_and_yaw() {
    UavModelConfig cfg{};
    cfg.velocity_response_inv_s = 2.0;
    cfg.max_accel_mps2 = 20.0;
    cfg.wind_accel_gain_per_s = 0.5;
    UavModel model(cfg);
    model.set_wind({4.0, 0.0, 0.0});
    for (int i = 0; i < 500; ++i) {
        model.step(0.01, {0.0, 0.0, 0.0});
    }
    // Steady state v = (wind_gain / response) * wind = 1.0 m/s.
    CHECK_NEAR(model.state().velocity_mps.x, 1.0, 0.02);
    CHECK(model.state().position_m.x > 4.0);

    model.set_wind({0.0, 0.0, 0.0});
    model.reset({});
    for (int i = 0; i < 300; ++i) {
        model.step(0.01, {0.0, 5.0, 0.0});
    }
    CHECK_NEAR(model.state().yaw_rad, 3.14159265358979323846 / 2.0, 0.05);
    CHECK(std::fabs(model.state().yaw_rate_rps) > 0.0 || std::fabs(model.state().yaw_rad) > 1.5);
}

void test_waypoint_follower() {
    WaypointFollowerConfig cfg{};
    cfg.cruise_speed_mps = 5.0;
    cfg.acceptance_radius_m = 1.0;
    WaypointFollower follower({{10.0, 0.0, 0.0}, {10.0, 10.0, 0.0}}, cfg);
    CHECK(!follower.mission_complete());
    CHECK(follower.current_index() == 0);

    Vec3 v = follower.target_velocity({0.0, 0.0, 0.0});
    CHECK_NEAR(v.x, 5.0, 1e-9);
    CHECK_NEAR(v.y, 0.0, 1e-9);

    // Entering acceptance radius advances to second waypoint.
    v = follower.target_velocity({10.0, 0.0, 0.0});
    CHECK(follower.current_index() == 1);
    CHECK_NEAR(v.x, 0.0, 1e-9);
    CHECK_NEAR(v.y, 5.0, 1e-9);

    v = follower.target_velocity({10.0, 10.0, 0.0});
    CHECK(follower.mission_complete());
    CHECK_NEAR(v.x, 0.0, 1e-9);
    CHECK_NEAR(v.z, 0.0, 1e-9);
}

void test_sensor_suite() {
    SensorNoiseConfig cfg{};
    cfg.seed = 77;
    cfg.gps_pos_stddev_m = 1.5;
    cfg.baro_alt_stddev_m = 0.4;
    cfg.accel_stddev_mps2 = 0.15;
    cfg.accel_bias_mps2 = {0.08, -0.03, 0.02};
    cfg.gyro_stddev_rps = 0.005;
    cfg.gyro_bias_rps = {0.0, 0.0, 0.002};

    UavState truth{};
    truth.position_m = {10.0, 20.0, 30.0};
    truth.velocity_mps = {1.0, 2.0, 0.0};
    truth.accel_mps2 = {1.0, -2.0, 0.5};
    truth.yaw_rad = 0.3;
    truth.yaw_rate_rps = 0.25;

    SensorSuite a(cfg);
    SensorSuite b(cfg);
    const auto sa = a.sample(1000, truth);
    const auto sb = b.sample(1000, truth);
    CHECK(sa.has_gps_fix && sb.has_gps_fix);
    CHECK(sa.accel_mps2.x == sb.accel_mps2.x);
    CHECK(sa.accel_mps2.y == sb.accel_mps2.y);
    CHECK(sa.gps_pos_m.x == sb.gps_pos_m.x);
    CHECK(sa.baro_alt_m == sb.baro_alt_m);
    CHECK(sa.gyro_rps.z == sb.gyro_rps.z);

    a.set_gps_denied(true);
    const auto denied = a.sample(2000, truth);
    CHECK(!denied.has_gps_fix);
    CHECK(denied.gps_pos_m.x == 0.0 && denied.gps_pos_m.y == 0.0 && denied.gps_pos_m.z == 0.0);

    // Statistical sanity over many samples: means track truth + configured bias.
    SensorSuite stats(cfg);
    stats.set_gps_denied(false);
    double ax = 0.0;
    double az = 0.0;
    double gz = 0.0;
    double baro = 0.0;
    double gpsx = 0.0;
    constexpr int kN = 3000;
    for (int i = 0; i < kN; ++i) {
        const auto s = stats.sample(static_cast<std::uint64_t>(i) * std::uint64_t{1000}, truth);
        ax += s.accel_mps2.x;
        az += s.accel_mps2.z;
        gz += s.gyro_rps.z;
        baro += s.baro_alt_m;
        gpsx += s.gps_pos_m.x;
    }
    CHECK_NEAR(ax / kN, truth.accel_mps2.x + cfg.accel_bias_mps2.x, 0.02);
    CHECK_NEAR(az / kN, truth.accel_mps2.z + cfg.accel_bias_mps2.z, 0.02);
    CHECK_NEAR(gz / kN, truth.yaw_rate_rps + cfg.gyro_bias_rps.z, 0.001);
    CHECK_NEAR(baro / kN, truth.position_m.z, 0.05);
    CHECK_NEAR(gpsx / kN, truth.position_m.x, 0.2);
}

}  // namespace

int main() {
    test_uav_model_kinematics();
    test_uav_model_wind_and_yaw();
    test_waypoint_follower();
    test_sensor_suite();
    std::cout << "[PASS] sim.model (kinematics, wind, waypoints, deterministic sensors)\n";
    return 0;
}
