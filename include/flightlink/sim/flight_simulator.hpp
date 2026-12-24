#pragma once

#include <cstdint>
#include <vector>

#include "flightlink/core/types.hpp"
#include "flightlink/fcs/failsafe_fsm.hpp"
#include "flightlink/nav/ekf.hpp"
#include "flightlink/sim/sensors.hpp"
#include "flightlink/sim/uav_model.hpp"
#include "flightlink/sim/waypoint_follower.hpp"

namespace flightlink::sim {

struct FlightSimulatorConfig {
    std::uint64_t seed = 42;
    Vec3 initial_position_m{0.0, 0.0, 10.0};
    Vec3 initial_velocity_mps{0.0, 0.0, 0.0};
    double geofence_radius_m = 250.0;
    TimestampNs link_timeout_ns = 1'500'000'000ULL;
    TimestampNs gps_timeout_ns = 2'000'000'000ULL;
    std::vector<Vec3> waypoints{
        {60.0, 0.0, 15.0},
        {60.0, 60.0, 15.0},
        {0.0, 60.0, 15.0},
        {0.0, 0.0, 15.0},
    };
    WaypointFollowerConfig waypoint_config{};
    UavModelConfig uav_config{};
    SensorNoiseConfig sensor_config{};
    nav::EkfConfig ekf_config{};
};

/// Deterministic integration of UAV kinematics, sensors, EKF and failsafe FSM.
/// Shared by the real-time UAV app, the HIL runner and tests.
class FlightSimulator {
public:
    explicit FlightSimulator(FlightSimulatorConfig config = {});

    // One-shot commands consumed on the next step().
    void request_arm() noexcept { pending_arm_ = true; }
    void request_disarm() noexcept { pending_disarm_ = true; }
    void request_start_mission() noexcept { pending_start_mission_ = true; }
    void request_trigger_rtl() noexcept { pending_trigger_rtl_ = true; }
    void request_emergency_land() noexcept { pending_emergency_land_ = true; }

    // Timed fault injection helpers.
    void request_gps_deny(TimestampNs now_ns, double duration_s);
    void request_wind_gust(TimestampNs now_ns, const Vec3& wind_mps, double duration_s);
    void note_gcs_heartbeat(TimestampNs now_ns) noexcept { last_heartbeat_ns_ = now_ns; }

    void step(TimestampNs now_ns, double dt_s);

    [[nodiscard]] const UavState& truth() const noexcept { return uav_.state(); }
    [[nodiscard]] const SensorSample& last_sensor() const noexcept { return last_sensor_; }
    [[nodiscard]] const nav::ExtendedKalmanFilter& ekf() const noexcept { return ekf_; }
    [[nodiscard]] const fcs::FailsafeFsm& fsm() const noexcept { return fsm_; }
    [[nodiscard]] fcs::FlightState fsm_state() const noexcept { return fsm_.state(); }
    [[nodiscard]] const NavTelemetry& nav_telemetry() const noexcept { return nav_telemetry_; }
    [[nodiscard]] bool gps_denied() const noexcept { return gps_denied_; }
    [[nodiscard]] bool mission_complete() const noexcept { return follower_.mission_complete(); }
    [[nodiscard]] const WaypointFollower& waypoint_follower() const noexcept { return follower_; }
    [[nodiscard]] const FlightSimulatorConfig& config() const noexcept { return config_; }

private:
    FlightSimulatorConfig config_;
    UavModel uav_;
    SensorSuite sensors_;
    WaypointFollower follower_;
    nav::ExtendedKalmanFilter ekf_;
    fcs::FailsafeFsm fsm_;

    SensorSample last_sensor_{};
    NavTelemetry nav_telemetry_{};
    TimestampNs last_heartbeat_ns_ = 0;
    TimestampNs last_gps_fix_ns_ = 0;
    TimestampNs next_gps_update_ns_ = 0;
    TimestampNs next_baro_update_ns_ = 0;
    TimestampNs gps_deny_until_ns_ = 0;
    TimestampNs wind_gust_until_ns_ = 0;
    Vec3 wind_gust_mps_{};
    bool gps_denied_ = false;

    bool pending_arm_ = false;
    bool pending_disarm_ = false;
    bool pending_start_mission_ = false;
    bool pending_trigger_rtl_ = false;
    bool pending_emergency_land_ = false;
};

}  // namespace flightlink::sim
