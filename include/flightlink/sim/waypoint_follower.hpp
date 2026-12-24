#pragma once

#include <cstddef>
#include <vector>

#include "flightlink/core/types.hpp"

namespace flightlink::sim {

struct WaypointFollowerConfig {
    double cruise_speed_mps = 12.0;
    double acceptance_radius_m = 3.0;
};

/// Deterministic 3D waypoint follower generating a target velocity command.
class WaypointFollower {
public:
    explicit WaypointFollower(
        std::vector<Vec3> waypoints = {},
        WaypointFollowerConfig config = {});

    void reset(std::vector<Vec3> waypoints);
    void reset_mission();
    [[nodiscard]] Vec3 target_velocity(const Vec3& current_pos_m);
    [[nodiscard]] bool mission_complete() const noexcept { return index_ >= waypoints_.size(); }
    [[nodiscard]] std::size_t current_index() const noexcept { return index_; }
    [[nodiscard]] const std::vector<Vec3>& waypoints() const noexcept { return waypoints_; }
    [[nodiscard]] const WaypointFollowerConfig& config() const noexcept { return config_; }

private:
    std::vector<Vec3> waypoints_;
    WaypointFollowerConfig config_;
    std::size_t index_ = 0;
};

}  // namespace flightlink::sim
