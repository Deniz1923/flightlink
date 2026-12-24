#pragma once

#include <cstdint>
#include <string_view>

#include "flightlink/core/types.hpp"

namespace flightlink::fcs {

enum class FlightState : std::uint8_t {
    Idle = 0,
    Armed = 1,
    Mission = 2,
    GpsDegraded = 3,
    LinkLossRtl = 4,
    EmergencyLand = 5,
};

struct FailsafeConfig {
    double geofence_radius_m = 250.0;
    TimestampNs link_timeout_ns = 1'500'000'000ULL;  // 1.5 s
    TimestampNs gps_timeout_ns = 2'000'000'000ULL;   // 2.0 s
};

struct FailsafeInputs {
    TimestampNs now_ns = 0;
    TimestampNs last_gcs_heartbeat_ns = 0;
    TimestampNs last_gps_fix_ns = 0;
    Vec3 estimated_pos_m{};
    bool arm_command = false;
    bool disarm_command = false;
    bool start_mission_command = false;
    bool trigger_rtl_command = false;
    bool emergency_land_command = false;
};

[[nodiscard]] std::string_view to_string(FlightState state) noexcept;
[[nodiscard]] bool flight_state_from_string(std::string_view name, FlightState& out) noexcept;

/// Deterministic flight fail-safe state machine.
class FailsafeFsm {
public:
    explicit FailsafeFsm(FailsafeConfig config = {});

    FlightState step(const FailsafeInputs& in) noexcept;
    void reset() noexcept { state_ = FlightState::Idle; }
    [[nodiscard]] FlightState state() const noexcept { return state_; }
    [[nodiscard]] const FailsafeConfig& config() const noexcept { return config_; }
    [[nodiscard]] bool is_inside_geofence(const Vec3& pos_m) const noexcept;

private:
    FailsafeConfig config_;
    FlightState state_ = FlightState::Idle;
};

}  // namespace flightlink::fcs
