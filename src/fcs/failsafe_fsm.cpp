#include "flightlink/fcs/failsafe_fsm.hpp"

namespace flightlink::fcs {

std::string_view to_string(FlightState state) noexcept {
    switch (state) {
        case FlightState::Idle: return "IDLE";
        case FlightState::Armed: return "ARMED";
        case FlightState::Mission: return "MISSION";
        case FlightState::GpsDegraded: return "GPS_DEGRADED";
        case FlightState::LinkLossRtl: return "LINK_LOSS_RTL";
        case FlightState::EmergencyLand: return "EMERGENCY_LAND";
    }
    return "UNKNOWN";
}

bool flight_state_from_string(std::string_view name, FlightState& out) noexcept {
    if (name == "IDLE") {
        out = FlightState::Idle;
        return true;
    }
    if (name == "ARMED") {
        out = FlightState::Armed;
        return true;
    }
    if (name == "MISSION") {
        out = FlightState::Mission;
        return true;
    }
    if (name == "GPS_DEGRADED") {
        out = FlightState::GpsDegraded;
        return true;
    }
    if (name == "LINK_LOSS_RTL") {
        out = FlightState::LinkLossRtl;
        return true;
    }
    if (name == "EMERGENCY_LAND") {
        out = FlightState::EmergencyLand;
        return true;
    }
    return false;
}

FailsafeFsm::FailsafeFsm(FailsafeConfig config) : config_(config) {}

bool FailsafeFsm::is_inside_geofence(const Vec3& pos_m) const noexcept {
    const double r2 = pos_m.x * pos_m.x + pos_m.y * pos_m.y;
    return r2 <= (config_.geofence_radius_m * config_.geofence_radius_m);
}

FlightState FailsafeFsm::step(const FailsafeInputs& in) noexcept {
    if (in.emergency_land_command) {
        state_ = FlightState::EmergencyLand;
        return state_;
    }

    if (state_ == FlightState::Idle) {
        if (in.arm_command) {
            state_ = FlightState::Armed;
        }
        return state_;
    }

    if (state_ == FlightState::Armed) {
        if (in.disarm_command) {
            state_ = FlightState::Idle;
        } else if (in.start_mission_command) {
            state_ = FlightState::Mission;
        }
        return state_;
    }

    if (state_ == FlightState::EmergencyLand) {
        return state_;
    }

    // Active flight safety checks (Mission / GpsDegraded / LinkLossRtl).
    const bool link_lost = (in.now_ns >= in.last_gcs_heartbeat_ns) &&
                           ((in.now_ns - in.last_gcs_heartbeat_ns) > config_.link_timeout_ns);
    const bool gps_lost = (in.now_ns >= in.last_gps_fix_ns) &&
                          ((in.now_ns - in.last_gps_fix_ns) > config_.gps_timeout_ns);
    const bool geofence_breach = !is_inside_geofence(in.estimated_pos_m);

    if (state_ == FlightState::LinkLossRtl) {
        // RTL is latched until an explicit reset or emergency override.
        return state_;
    }

    if (in.trigger_rtl_command || link_lost || geofence_breach) {
        state_ = FlightState::LinkLossRtl;
    } else if (gps_lost) {
        state_ = FlightState::GpsDegraded;
    } else if (state_ == FlightState::GpsDegraded) {
        state_ = FlightState::Mission;
    }

    return state_;
}

}  // namespace flightlink::fcs
