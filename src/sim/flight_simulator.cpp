#include "flightlink/sim/flight_simulator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace flightlink::sim {

namespace {

constexpr TimestampNs kGpsUpdatePeriodNs = 200'000'000ULL;   // 5 Hz
constexpr TimestampNs kBaroUpdatePeriodNs = 50'000'000ULL;   // 20 Hz
constexpr TimestampNs kNanosecondsPerSecond = 1'000'000'000ULL;

SensorNoiseConfig with_seed(SensorNoiseConfig config, std::uint64_t seed) {
    config.seed = seed;
    return config;
}

TimestampNs duration_to_ns(double duration_s) noexcept {
    if (!std::isfinite(duration_s) || !(duration_s > 0.0)) {
        return 0;
    }
    const double clamped = std::min(duration_s, 1.0e6);
    return static_cast<TimestampNs>(std::llround(clamped * static_cast<double>(kNanosecondsPerSecond)));
}

TimestampNs saturating_end(TimestampNs now_ns, TimestampNs duration_ns) noexcept {
    const TimestampNs max = std::numeric_limits<TimestampNs>::max();
    if (duration_ns > max - now_ns) {
        return max;
    }
    return now_ns + duration_ns;
}

}  // namespace

FlightSimulator::FlightSimulator(FlightSimulatorConfig config)
    : config_(std::move(config)),
      uav_(config_.uav_config),
      sensors_(with_seed(config_.sensor_config, config_.seed)),
      follower_(config_.waypoints, config_.waypoint_config),
      ekf_(config_.ekf_config),
      fsm_(fcs::FailsafeConfig{
          config_.geofence_radius_m,
          config_.link_timeout_ns,
          config_.gps_timeout_ns}) {
    UavState initial{};
    initial.position_m = config_.initial_position_m;
    initial.velocity_mps = config_.initial_velocity_mps;
    uav_.reset(initial);
    ekf_.reset(config_.initial_position_m, config_.initial_velocity_mps, 0.0);
    nav_telemetry_.truth_pos = config_.initial_position_m;
    nav_telemetry_.ekf_pos = config_.initial_position_m;
}

void FlightSimulator::request_gps_deny(TimestampNs now_ns, double duration_s) {
    const TimestampNs ns = duration_to_ns(duration_s);
    if (ns == 0) {
        return;
    }
    gps_deny_until_ns_ = std::max(gps_deny_until_ns_, saturating_end(now_ns, ns));
}

void FlightSimulator::request_wind_gust(TimestampNs now_ns, const Vec3& wind_mps, double duration_s) {
    const TimestampNs ns = duration_to_ns(duration_s);
    if (ns == 0) {
        return;
    }
    wind_gust_mps_ = wind_mps;
    wind_gust_until_ns_ = std::max(wind_gust_until_ns_, saturating_end(now_ns, ns));
}

void FlightSimulator::step(TimestampNs now_ns, double dt_s) {
    if (dt_s <= 0.0) {
        return;
    }

    gps_denied_ = now_ns < gps_deny_until_ns_;
    sensors_.set_gps_denied(gps_denied_);
    const bool wind_active = now_ns < wind_gust_until_ns_;
    uav_.set_wind(wind_active ? wind_gust_mps_ : Vec3{});

    fcs::FailsafeInputs inputs{};
    inputs.now_ns = now_ns;
    inputs.last_gcs_heartbeat_ns = last_heartbeat_ns_;
    inputs.last_gps_fix_ns = last_gps_fix_ns_;
    inputs.estimated_pos_m = ekf_.position();
    inputs.arm_command = pending_arm_;
    inputs.disarm_command = pending_disarm_;
    inputs.start_mission_command = pending_start_mission_;
    inputs.trigger_rtl_command = pending_trigger_rtl_;
    inputs.emergency_land_command = pending_emergency_land_;

    pending_arm_ = false;
    pending_disarm_ = false;
    pending_start_mission_ = false;
    pending_trigger_rtl_ = false;
    pending_emergency_land_ = false;

    const fcs::FlightState state = fsm_.step(inputs);

    Vec3 target_velocity{};
    switch (state) {
        case fcs::FlightState::Idle:
        case fcs::FlightState::Armed:
            break;
        case fcs::FlightState::Mission:
        case fcs::FlightState::GpsDegraded:
            target_velocity = follower_.target_velocity(uav_.state().position_m);
            break;
        case fcs::FlightState::LinkLossRtl: {
            const Vec3 home{0.0, 0.0, config_.initial_position_m.z};
            const Vec3 to_home = home - uav_.state().position_m;
            const double distance = norm(to_home);
            if (distance > config_.waypoint_config.acceptance_radius_m) {
                target_velocity = to_home * (config_.waypoint_config.cruise_speed_mps / distance);
            }
            break;
        }
        case fcs::FlightState::EmergencyLand:
            if (uav_.state().position_m.z > 0.0) {
                target_velocity = {0.0, 0.0, -2.0};
            }
            break;
    }

    uav_.step(dt_s, target_velocity);

    const SensorSample sample = sensors_.sample(now_ns, uav_.state());
    last_sensor_ = sample;
    if (sample.has_gps_fix) {
        last_gps_fix_ns_ = now_ns;
    }

    ekf_.predict(sample, dt_s);
    if (sample.has_gps_fix && now_ns >= next_gps_update_ns_) {
        ekf_.update_gps(sample.gps_pos_m);
        next_gps_update_ns_ = now_ns + kGpsUpdatePeriodNs;
    }
    if (now_ns >= next_baro_update_ns_) {
        ekf_.update_baro(sample.baro_alt_m);
        next_baro_update_ns_ = now_ns + kBaroUpdatePeriodNs;
    }

    nav_telemetry_.timestamp_ns = now_ns;
    nav_telemetry_.truth_pos = uav_.state().position_m;
    nav_telemetry_.ekf_pos = ekf_.position();
    nav_telemetry_.ekf_vel = ekf_.velocity();
    nav_telemetry_.yaw_rad = ekf_.yaw_rad();
    nav_telemetry_.fsm_state = static_cast<std::uint8_t>(state);
    nav_telemetry_.gps_valid = sample.has_gps_fix ? 1U : 0U;
}

}  // namespace flightlink::sim
