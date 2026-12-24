#include "flightlink/sim/waypoint_follower.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace flightlink::sim {

WaypointFollower::WaypointFollower(std::vector<Vec3> waypoints, WaypointFollowerConfig config)
    : waypoints_(std::move(waypoints)), config_(config) {}

void WaypointFollower::reset(std::vector<Vec3> waypoints) {
    waypoints_ = std::move(waypoints);
    index_ = 0;
}

void WaypointFollower::reset_mission() {
    index_ = 0;
}

Vec3 WaypointFollower::target_velocity(const Vec3& current_pos_m) {
    while (index_ < waypoints_.size()) {
        const Vec3 to_wp = waypoints_[index_] - current_pos_m;
        const double distance = norm(to_wp);
        if (distance <= config_.acceptance_radius_m) {
            ++index_;
            continue;
        }
        const double speed = std::max(0.0, config_.cruise_speed_mps);
        return to_wp * (speed / distance);
    }
    return {};
}

}  // namespace flightlink::sim
