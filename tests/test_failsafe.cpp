#include <cassert>
#include <iostream>

#include "flightlink/fcs/failsafe_fsm.hpp"

int main() {
    using namespace flightlink::fcs;

    FailsafeFsm fsm({.geofence_radius_m = 100.0,
                     .link_timeout_ns = 1'000'000'000ULL,
                     .gps_timeout_ns = 2'000'000'000ULL});

    assert(fsm.state() == FlightState::Idle);
    assert(fsm.step({.arm_command = true}) == FlightState::Armed);
    assert(fsm.step({.start_mission_command = true}) == FlightState::Mission);

    // GPS timeout triggers GpsDegraded
    assert(fsm.step({
               .now_ns = 5'000'000'000ULL,
               .last_gcs_heartbeat_ns = 4'800'000'000ULL,
               .last_gps_fix_ns = 2'000'000'000ULL,
               .estimated_pos_m = {10.0, 20.0, 30.0},
           }) == FlightState::GpsDegraded);

    // GPS recovery returns to Mission
    assert(fsm.step({
               .now_ns = 5'500'000'000ULL,
               .last_gcs_heartbeat_ns = 5'400'000'000ULL,
               .last_gps_fix_ns = 5'400'000'000ULL,
               .estimated_pos_m = {10.0, 20.0, 30.0},
           }) == FlightState::Mission);

    // Geofence breach triggers LinkLossRtl
    assert(fsm.step({
               .now_ns = 6'000'000'000ULL,
               .last_gcs_heartbeat_ns = 5'900'000'000ULL,
               .last_gps_fix_ns = 5'900'000'000ULL,
               .estimated_pos_m = {150.0, 0.0, 30.0},
           }) == FlightState::LinkLossRtl);

    // Emergency command overrides all states
    assert(fsm.step({.emergency_land_command = true}) == FlightState::EmergencyLand);

    std::cout << "[PASS] fcs.failsafe (transitions, GPS degradation/recovery, geofence RTL)\n";
    return 0;
}
